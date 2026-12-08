/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include "localizer.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "TagModel.h"
#include "config.h"
#include "gtsam/nonlinear/BayesTreeMarginalizationHelper.h"
#include "gtsam/nonlinear/Expression.h"

using namespace gtsam;
using symbol_shorthand::S;
using symbol_shorthand::X;

constexpr int NUM_CORNERS = 4;
// States older than this (timestamps are us) are marginalized out; frames
// older than the window are dropped.
// ponytail: fixed; make it config if a robot needs a longer vision delay.
constexpr double kSmootherLagUs = 5e6;

// Default prior on each camera's mount around the configured robotTcam
// (per-camera config mountRotNoise / mountTransNoise): 1 deg roll/pitch/yaw,
// 1 cm per axis, the size of the sim's mount error (SIM_NOISE=cam). Looser
// (1.5 deg / 1.5 cm) fixed cam slightly better but let outlier frames drag
// the mounts.
const auto kCameraMountPrior = MountPriorNoise(CameraConfig{}.mountRotNoise,
                                               CameraConfig{}.mountTransNoise);
// How far the cameras' summed translation correction may stray from zero
const auto kCameraCommonShiftNoise = noiseModel::Isotropic::Sigma(3, 0.002);
// A new mount key per camera each second, joined to the last one rigidly
// (1e-4 rad / 0.1 mm: a constant, kept nonzero for conditioning)
constexpr uint64_t kMountStepUs = 1'000'000;
const auto kMountStepNoise = noiseModel::Isotropic::Sigma(6, 1e-4);
// A reported robotTcam within this (rad / m) of the chain's anchor is the same
// mount: float jitter in what the robot publishes doesn't start a new chain.
constexpr double kSameMountTol = 1e-6;
// Odometry translation scale: prior around 1 at Reset, then a new key every
// period, linked by a random walk of kScaleWalkPerSqrtSec. The scale is only
// observable while driving with tags in view; otherwise it just holds.
// ponytail: one scalar for all directions. Direction-dependent bias (carpet
// nap) only gets its average; a per-axis scale is the upgrade if that bites.
constexpr double kScalePriorSigma = 0.1;
constexpr double kScaleWalkPerSqrtSec = 0.01;
constexpr uint64_t kScaleKeyPeriodUs = 1'000'000;

// odometry step with its translation multiplied by s; rotation (gyro) is kept
static Pose3 ScaleTranslation(const Pose3 &delta, double s,
                              OptionalJacobian<6, 1> H = {}) {
  if (H) {
    // d/ds of the translation, in the scaled pose's own frame
    *H << Vector3::Zero(), delta.rotation().unrotate(delta.translation());
  }
  return Pose3(delta.rotation(), s * delta.translation());
}

FixedLagSmoother::Result TimeOrderedSmoother::update(
    const NonlinearFactorGraph &newFactors, const Values &newTheta,
    const KeyTimestampMap &timestamps, const FactorIndices &factorsToRemove) {
  // The base smoother orders the keys iSAM2 re-eliminates as "expiring keys
  // first, the rest by COLAMD" (or, with newestKeysLast, "new factors' keys
  // last"). Either way COLAMD is free to eliminate a newer key before an
  // older one. Then a new state can land below its predecessor in the Bayes
  // tree, so every update re-eliminates the chain up to the root, or the
  // oldest state ends up above newer ones and is no leaf when it expires, so
  // the marginalization re-eliminates its whole subtree (up to the window).
  // The scale key, joined to its second's ~50 states, made COLAMD do both
  // far more often (#19: loop median +47%, p99 2x on the RUBIK Pi).
  //
  // So constrain every key to its own timestamp: one group per distinct
  // time, oldest first. Each scale key is stamped with its newest state and
  // is eliminated right after it. The tree is then a chain in time: the
  // oldest key is always a leaf, the newest is in the root, and an update
  // re-eliminates only from the oldest key it touches (a late camera frame,
  // a relinearized state) to the newest.
  //
  // iSAM2 keeps only the groups of the keys it re-eliminates, so the labels
  // have gaps; Ordering::ColamdConstrained compacts them since borglab/gtsam
  // de0df86df (in our pinned develop, not in 4.3.0, where gaps past the key
  // count overrun CCOLAMD).
  // ponytail: a copy of the core of the base update (GTSAM develop
  // 2026-12-02) without its pending-value, retain/release and validation
  // handling, none of which the localizer uses: every key it stamps comes
  // with a factor.
  updateKeyTimestampMap(timestamps);
  const KeyVector expiring =
      findKeysBefore(getCurrentTimestamp() - smootherLag_);

  // Normally empty now; kept so a non-leaf expiring key is still handled.
  const auto additional =
      BayesTreeMarginalizationHelper<ISAM2>::gatherAdditionalKeysToReEliminate(
          isam_, expiring);
  KeyList reeliminate(additional.begin(), additional.end());
  // The order only applies to keys iSAM2 re-eliminates. A key stamped with
  // the current time but in no new factor (with #23, a camera mount that saw
  // no tag this update) would keep its old place, sink as newer states are
  // added above it, and pull that whole stretch back in when a factor finally
  // touches it. Re-eliminating the current keys every update keeps them in
  // the root, where that costs nothing extra.
  const double now = getCurrentTimestamp();
  const VariableIndex &variableIndex = isam_.getVariableIndex();
  for (auto it = timestampKeyMap_.lower_bound(now);
       it != timestampKeyMap_.end(); ++it)
    if (variableIndex.find(it->second) != variableIndex.end())
      reeliminate.push_back(it->second);
  // Groups: one per distinct timestamp, oldest first. iSAM2 copies and
  // filters this map every update, which for the whole window cost ~0.5 ms
  // on the RUBIK Pi. So except on updates where iSAM2 may relinearize (and
  // so re-eliminate keys we can't predict), give groups only to the keys it
  // will re-eliminate: those of the new factors and the extra keys, and every
  // clique above them up to the root. A key iSAM2 re-eliminates without a
  // group would go first (group 0), with the expiring keys.
  ++updates_;
  const ISAM2Params &isamParams = isam_.params();
  const bool mayRelinearize = isamParams.enableRelinearization &&
                              updates_ % isamParams.relinearizeSkip == 0;
  FastMap<Key, int> groups;
  // Small windows (just after a reset) may take iSAM2's batch path, which
  // re-eliminates everything; the full map is cheap there anyway.
  if (mayRelinearize || timestampKeyMap_.size() < 64) {
    int group = 0;
    double lastTime = -1;
    for (const auto &[time, key] : timestampKeyMap_) {
      if (time != lastTime) {
        ++group;
        lastTime = time;
      }
      groups[key] = group;
    }
  } else {
    KeySet affected;
    const auto &nodes = isam_.nodes();
    const auto addPath = [&](Key key) {
      const auto node = nodes.find(key);
      if (node == nodes.end()) {
        affected.insert(key);
        return;
      }
      for (ISAM2::sharedClique c = node->second; c; c = c->parent()) {
        bool added = false;
        for (Key frontal : c->conditional()->frontals())
          added |= affected.insert(frontal).second;
        if (!added)
          break; // this clique and everything above it is already in
      }
    };
    for (Key key : newFactors.keys())
      addPath(key);
    for (Key key : reeliminate)
      addPath(key);
    std::vector<std::pair<double, Key>> byTime;
    byTime.reserve(affected.size());
    for (Key key : affected)
      if (const auto t = keyTimestampMap_.find(key);
          t != keyTimestampMap_.end())
        byTime.emplace_back(t->second, key);
    std::sort(byTime.begin(), byTime.end());
    int group = 0;
    double lastTime = -1;
    for (const auto &[time, key] : byTime) {
      if (time != lastTime) {
        ++group;
        lastTime = time;
      }
      groups[key] = group;
    }
  }
  for (Key key : expiring)
    groups[key] = 0;

  isamResult_ = isam_.update(newFactors, newTheta, factorsToRemove, groups, {},
                             reeliminate);
  if (!expiring.empty())
    isam_.marginalizeLeaves(FastList<Key>(expiring.begin(), expiring.end()));
  eraseKeyTimestampMap(expiring);
  return Result();
}

// Planar prior (config planarPrior): the robot drives on the floor, so hold
// z/roll/pitch near 0 and they can't drift during vision gaps and leak into
// x/y/yaw. Sigmas cover field tilt and carpet: 0.025 rad (~1.4 deg) roll and
// pitch, 5 cm z; x/y/yaw are effectively free. Not bumps or ramps: while the
// robot really is tilted it reads z/pitch wrong and pushes the tilt into the
// camera mounts, so turn it off for a field with them. Pose3 tangent order,
// body frame: [rx ry rz] [tx ty tz].
const auto kPlanarNoise = noiseModel::Diagonal::Sigmas(
    (Vector6() << Vector3(0.025, 0.025, 1e3), Vector3(1e3, 1e3, 0.05))
        .finished());
Localizer::Localizer(bool planarPrior) : planarPrior(planarPrior) {
  IncrementalFixedLagSmootherParams parameters;
  parameters.isam2.findUnusedFactorSlots = true;
  // Unused: TimeOrderedSmoother sets the whole ordering itself.
  parameters.newestKeysLast = false;
  parameters.isam2.print();

  smootherISAM2 = TimeOrderedSmoother(kSmootherLagUs, parameters);
}

void Localizer::Reset(Pose3 wTr, SharedNoiseModel noise, uint64_t timeUs) {
  // Anchor graph using initial pose. I subtract one to make sure that we dont
  // add this time to the estimate map twice
  timeUs -= 1;

  currStateIdx = X(timeUs);

  // smootherParams(), not params(): params() is only the iSAM2 part and would
  // silently restore newestKeysLast = true.
  smootherISAM2 = TimeOrderedSmoother(smootherISAM2.smootherLag(),
                                      smootherISAM2.smootherParams());

  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();
  odomDeltaInto.clear();
  cameraMounts.clear();
  warnedSnapping = false;

  graph.addPrior(currStateIdx, wTr, noise);
  AddPlanarPrior(currStateIdx, wTr);
  currentEstimate.insert(currStateIdx, wTr);
  newTimestamps[currStateIdx] = timeUs;

  wTb_latest = wTr;

  // Wheel wear doesn't change at a pose reset: keep the learned scale, with
  // the fresh prior's sigma. A scale outside the prior's 3 sigma likely comes
  // from a diverged solve (the runner resets after one), so start over at 1.
  if (!(std::abs(scale_latest - 1.0) <= 3 * kScalePriorSigma))
    scale_latest = 1.0;
  currScaleKey = S(timeUs);
  currScaleTimeUs = timeUs;
  graph.addPrior(currScaleKey, scale_latest,
                 noiseModel::Isotropic::Sigma(1, kScalePriorSigma));
  currentEstimate.insert(currScaleKey, scale_latest);
  newTimestamps[currScaleKey] = timeUs;
}

void Localizer::AddOdometry(OdometryObservation odom) {
  const Pose3 &poseDelta = odom.poseDelta;
  const SharedNoiseModel &odometryNoise = odom.odometryNoise;
  uint64_t timeUs = odom.timeUs;

  Key newStateIdx = X(timeUs);
  if (newStateIdx <= currStateIdx) {
    // A twist over zero time can't be a factor (it would tie the state to
    // itself), and recording it would overwrite the real step into this state.
    // An older one would add a second step into an existing state and move
    // the latest state back in time.
    std::println("Odometry at {} us is not after the latest state - skipping",
                 timeUs);
    return;
  }

  if (timeUs >= currScaleTimeUs + kScaleKeyPeriodUs) {
    const Key newScaleKey = S(timeUs);
    const double dtSec = (timeUs - currScaleTimeUs) * 1e-6;
    graph.emplace_shared<BetweenFactor<double>>(
        currScaleKey, newScaleKey, 0.0,
        noiseModel::Isotropic::Sigma(1,
                                     kScaleWalkPerSqrtSec * std::sqrt(dtSec)));
    currentEstimate.insert(newScaleKey, scale_latest);
    newTimestamps[newScaleKey] = timeUs;
    currScaleKey = newScaleKey;
    currScaleTimeUs = timeUs;
  }

  // Odometry factor from our last state to our new one: their relative pose
  // should match the reported step with its translation scaled.
  const Pose3_ scaledDelta(
      [poseDelta](const double &s, OptionalJacobian<6, 1> H) {
        return ScaleTranslation(poseDelta, s, H);
      },
      Double_(currScaleKey));
  graph.addExpressionFactor(
      between(scaledDelta, between(Pose3_(currStateIdx), Pose3_(newStateIdx))),
      Pose3(), odometryNoise);
  // Stamp the scale key with its newest state so the smoother marginalizes it
  // with that state. Stamped at first use, it left the window while ~50 of
  // its states were still in it, merging them into one dense clique; every
  // update then re-eliminated the whole tree (~7x loop time).
  newTimestamps[currScaleKey] = timeUs;

  // And get initial guess just by composing previous pose
  wTb_latest =
      wTb_latest.transformPoseFrom(ScaleTranslation(poseDelta, scale_latest));
  AddPlanarPrior(newStateIdx, wTb_latest);
  try {
    currentEstimate.insert(newStateIdx, wTb_latest);
  } catch (const std::exception &e) {
    std::println("Error inserting new state. Key: {}, Time: {}, Error: {}",
                 newStateIdx, timeUs, e.what());
  }

  newTimestamps[newStateIdx] = timeUs;
  odomDeltaInto[newStateIdx] = {currStateIdx, poseDelta};
  latestOdomTime = timeUs;

  currStateIdx = newStateIdx;
}

bool Localizer::AddTagObservation(CameraVisionObservation obs) {
  const auto &isamTimestamps = smootherISAM2.timestamps();
  const auto oldestState = OldestState();

  if (!oldestState) {
    // in practice, are timestamps that hit this point reusable in the future?
    // std::cerr << "No isam history yet - skipping" << std::endl;
    std::println("No isam history yet - skipping");
    return false;
  }

  if (obs.timeUs < oldestState->second) {
    std::cerr << "Timestamp is before even isam history - skipping"
              << std::endl;
    return false;
  }

  int tagID = obs.tagID;
  const Cal3_S2_ &cameraCal = obs.cameraCal;
  const std::vector<Point2> &corners = obs.corners;
  const SharedNoiseModel cameraNoise = obs.cameraNoise;
  const uint64_t timeUs = obs.timeUs;

  auto worldPcorners_opt = TagModel::WorldToCorners(tagID);
  if (!worldPcorners_opt) {
    // todo return bad thing
    std::println("Could not find tag {} in our map!", tagID);
    return false;
  }
  auto worldPcorners = worldPcorners_opt.value();

  Key newKey = X(timeUs);

  // Find the states bracketing this time, lower <= t < upper. Smoother and
  // pending states together form one timeline; keys sort by time.
  // A lower state always exists: frames older than the smoother were rejected
  // above.
  Key lower = 0, upper = 0;
  for (const FixedLagSmoother::KeyTimestampMap *m :
       {&isamTimestamps, &std::as_const(newTimestamps)}) {
    auto after = m->upper_bound(newKey);
    if (after != m->end() && (upper == 0 || after->first < upper))
      upper = after->first;
    if (after != m->begin() && std::prev(after)->first > lower)
      lower = std::prev(after)->first;
  }

  // Attach to the lower state with a constant offset interpolated along the
  // odometry delta to the upper state.
  // ponytail: sub-interval odom noise not modeled; insert a real state if it
  // ever matters.
  Key attachKey = lower;
  Pose3 lowerTobs;
  if (lower != newKey) {
    if (upper == 0) {
      std::println("Time {} is after latest state - skipping", timeUs);
      return false;
    }
    const double tLower = Symbol(lower).index(), tUpper = Symbol(upper).index();
    auto delta = odomDeltaInto.find(upper);
    if (delta != odomDeltaInto.end() && delta->second.first == lower) {
      const double alpha = (timeUs - tLower) / (tUpper - tLower);
      lowerTobs = Pose3::Expmap(alpha * Pose3::Logmap(delta->second.second));
    } else {
      if (!warnedSnapping) {
        std::println("No odometry delta into {}; snapping vision to nearest "
                     "state",
                     Symbol(upper).index());
        warnedSnapping = true;
      }
      if (tUpper - timeUs < timeUs - tLower)
        attachKey = upper;
    }
  }
  const Pose3_ worldTbody_fac(Pose3_(attachKey), &Pose3::transformPoseFrom,
                              Pose3_(lowerTobs));

  // A detected tag is in front of the camera. If the current estimate puts it
  // behind, the ID or robotTcam is wrong (or the estimate is): the projection
  // below doesn't check cheirality, so it would mirror the tag through the
  // camera center and fuse a nonsense fit.
  // ponytail: an estimate off by more than ~90 deg of yaw rejects every tag
  // and can't be pulled back by vision; the robot's prior has to be that good.
  const Pose3 worldTattach =
      currentEstimate.exists(attachKey)
          ? currentEstimate.at<Pose3>(attachKey)
          : smootherISAM2.calculateEstimate<Pose3>(attachKey);
  const Pose3 worldTcamera = worldTattach * lowerTobs * obs.robotTcamera;
  for (const Point3 &worldPcorner : worldPcorners) {
    if (worldTcamera.transformTo(worldPcorner).z() <= 0) {
      std::println("Tag {} at {} us is behind the camera - skipping", tagID,
                   timeUs);
      return false;
    }
  }

  // After the cheirality check: a rejected frame mustn't start a mount chain
  const Pose3_ robotTcamera_fac =
      MountFor(obs.cameraName, obs.robotTcamera,
               obs.mountNoise ? obs.mountNoise : kCameraMountPrior);

  // Cauchy kernel: a corner far off its prediction (misread tag ID, glare on
  // a corner) gets almost no weight instead of pulling at full weight. k = 3
  // whitened sigmas leaves vision correcting a few sigma of odometry drift at
  // nearly full weight; Huber still let wrong frames drag the pose tens of
  // cm, and k = 1 slowed drift correction. Weights are set when a factor is
  // linearized, normally on insertion at the current estimate, so the
  // default iSAM2 relinearization is enough.
  // ponytail: one fixed k. An estimate tens of sigma off (bad initial guess)
  // gets weak vision until it closes in; make k config if that bites.
  const auto cornerNoise = noiseModel::Robust::Create(
      noiseModel::mEstimator::Cauchy::Create(3.0), cameraNoise);

  for (size_t i = 0; i < NUM_CORNERS; i++) {
    // corner in image space
    Point2 measurement = corners[i];

    const auto prediction = PredictLandmarkImageLocation(
        worldTbody_fac, robotTcamera_fac, cameraCal, worldPcorners[i]);

    graph.addExpressionFactor(prediction, measurement, cornerNoise);
  }
  return true;
}

void Localizer::AddPlanarPrior(Key state, const Pose3 &guess) {
  if (!planarPrior)
    return;
  // Centered on the guess's x/y/yaw (which it barely constrains), so its error
  // is small and the body-frame rx/ry/tz read as roll/pitch/z.
  graph.addPrior(
      state,
      Pose3(Rot3::Rz(guess.rotation().yaw()), Point3(guess.x(), guess.y(), 0)),
      kPlanarNoise);
}

std::optional<std::pair<Key, double>> Localizer::OldestState() const {
  const auto &timestamps = smootherISAM2.timestamps();
  const auto oldest = timestamps.lower_bound(X(0));
  if (oldest == timestamps.end())
    return std::nullopt;
  return *oldest;
}

std::map<std::string, std::pair<Pose3, Pose3>>
Localizer::GetMountEstimates() const {
  std::map<std::string, std::pair<Pose3, Pose3>> out;
  for (const auto &[name, mount] : cameraMounts) {
    if (smootherISAM2.timestamps().contains(mount.key))
      out.emplace(name,
                  std::pair{mount.configured,
                            smootherISAM2.calculateEstimate<Pose3>(mount.key)});
  }
  return out;
}

Key Localizer::NewMountKey(const Pose3 &initial, uint64_t timeUs) {
  // 'C' sorts before every X key, out of the way of the time lookups
  const Key key = Symbol('C', nextCameraKey++);
  currentEstimate.insert(key, initial);
  newTimestamps[key] = timeUs;
  return key;
}

Pose3_ Localizer::MountFor(const std::string &cameraName,
                           const Pose3 &robotTcam,
                           const SharedNoiseModel &priorNoise) {
  const uint64_t nowUs = Symbol(currStateIdx).index();
  auto mount = cameraMounts.find(cameraName);
  if (mount != cameraMounts.end()) {
    const CameraMount &m = mount->second;
    if (m.configured.equals(robotTcam, kSameMountTol))
      return Pose3_(m.key);
    // A changed robotTcam starts a new chain at most once per kMountStepUs:
    // a turret or a recalibration loop can republish it every frame, and
    // each chain is a new variable, prior and common-shift factor. Until
    // then, the frame goes through the current chain plus the reported
    // change.
    if (nowUs < m.anchoredUs + kMountStepUs)
      return Pose3_(m.key) * Pose3_(m.configured.between(robotTcam));
  }

  // New camera or changed robotTcam: a new chain with a prior around the
  // reported value. The old chain stops being extended and marginalizes out.
  const Key key = NewMountKey(robotTcam, nowUs);
  graph.addPrior(key, robotTcam, priorNoise);
  cameraMounts.insert_or_assign(cameraName,
                                CameraMount{key, robotTcam, nowUs, nowUs});
  // Moving every camera the same way in the robot frame looks like a
  // body-frame robot offset, which biased odometry (wheel wear) also
  // produces; left free, the mounts soak that bias up and keep it (sim
  // MIXED wear 7.2 -> 8.1 cm RMS). Pin the summed translation correction
  // near zero so only the cameras' relative offsets are estimated.
  // ponytail: added once per new chain over the chains current then, and
  // never removed. Fine for cameras that all show up at startup; with 3+
  // cameras or re-anchors (at most one per camera per kMountStepUs), earlier
  // sums stay and over-constrain a little. Track and remove the old factor
  // if that matters.
  // A lone camera is left to its 1 cm prior: pinning it too changed nothing
  // beyond seed spread in sim (one camera, STRAIGHT/MIXED/SQUARE x
  // cam/wear/none, 3 seeds; e.g. MIXED wear 26.9 vs 27.2 cm RMS).
  if (cameraMounts.size() > 1) {
    Point3_ sum = translation(Pose3_(key));
    Point3 anchors = robotTcam.translation();
    for (const auto &[name, other] : cameraMounts) {
      if (other.key == key)
        continue;
      sum = sum + translation(Pose3_(other.key));
      anchors += other.configured.translation();
    }
    graph.addExpressionFactor(sum, anchors, kCameraCommonShiftNoise);
  }
  return Pose3_(key);
}

void Localizer::Optimize() {
  // Extend each camera's mount chain, so the current key never falls out of
  // the lag window and old ones marginalize with the poses they observed.
  const uint64_t nowUs = Symbol(currStateIdx).index();
  for (auto &[name, mount] : cameraMounts) {
    // Stamped with its newest pose, not its first: stamped at the start of its
    // second it was marginalized before ~50 poses that used it, which merged
    // them into one dense clique.
    newTimestamps[mount.key] = nowUs;
    if (nowUs < mount.sinceUs + kMountStepUs)
      continue;
    const Key next =
        NewMountKey(currentEstimate.exists(mount.key)
                        ? currentEstimate.at<Pose3>(mount.key)
                        : smootherISAM2.calculateEstimate<Pose3>(mount.key),
                    nowUs);
    graph.emplace_shared<BetweenFactor<Pose3>>(mount.key, next, Pose3(),
                                               kMountStepNoise);
    mount.key = next;
    mount.sinceUs = nowUs;
  }

  smootherISAM2.update(graph, currentEstimate, newTimestamps, factorsToRemove);

  // reset the graph; isam wants to be fed factors to be -added-
  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();

  // Drop odometry deltas for states the smoother has marginalized out
  if (const auto oldest = OldestState())
    odomDeltaInto.erase(odomDeltaInto.begin(),
                        odomDeltaInto.lower_bound(oldest->first));

  // And grab the estimate of only the latest pose (maximize laziness)
  // Cache for use with FK prediction when adding odom factors
  wTb_latest = smootherISAM2.calculateEstimate<Pose3>(currStateIdx);
  scale_latest = smootherISAM2.calculateEstimate<double>(currScaleKey);
}

Matrix Localizer::GetLatestMarginals() const {
  return smootherISAM2.marginalCovariance(GetCurrStateIdx());
}

Vector6 Localizer::GetPoseComponentStdDevs() const {
  Matrix marginals = GetLatestMarginals();
  return marginals.diagonal().cwiseSqrt();
}

const std::vector<wpi::math::Pose3d> Localizer::GetPoseHistory() const {
  // Plot all history, so grab the whole estimate
  Values result = smootherISAM2.calculateEstimate();

  auto start = currStateIdx - kSmootherLagUs;

  std::vector<wpi::math::Pose3d> ret;
  ret.reserve(1000);

  for (const Values::ConstKeyValuePair &estPair : result) {
    // robot states only, not camera mounts or scale keys
    if (Symbol(estPair.key).chr() != Symbol(currStateIdx).chr() ||
        estPair.key < start)
      continue;

    Pose3 est = estPair.value.cast<Pose3>();

    ret.emplace_back(wpi::math::Translation3d{wpi::units::meter_t{est.x()},
                                              wpi::units::meter_t{est.y()},
                                              wpi::units::meter_t{est.z()}},
                     wpi::math::Rotation3d{est.rotation().matrix()});
  }

  return ret;
}
