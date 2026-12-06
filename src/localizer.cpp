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

#include <cmath>
#include <optional>

#include "TagModel.h"
#include "gtsam/nonlinear/Expression.h"
#include "gtsam/nonlinear/BayesTreeMarginalizationHelper.h"

using namespace gtsam;
using symbol_shorthand::S;
using symbol_shorthand::X;

constexpr int NUM_CORNERS = 4;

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

FixedLagSmoother::Result
NewestLastSmoother::update(const NonlinearFactorGraph &newFactors,
                           const Values &newTheta,
                           const KeyTimestampMap &timestamps,
                           const FactorIndices &factorsToRemove) {
  // Same steps as IncrementalFixedLagSmoother::update, plus group 2. With
  // nothing to marginalize, no groups: iSAM2 then orders new keys last itself.
  // ponytail: a copy of gtsam's update (4.3); fixes to it upstream won't reach
  // here. Drop this class if gtsam learns to order new keys last itself.
  updateKeyTimestampMap(timestamps);
  const KeyVector marginalizable =
      findKeysBefore(getCurrentTimestamp() - smootherLag_);
  std::optional<FastMap<Key, int>> groups;
  if (!marginalizable.empty()) {
    groups.emplace();
    for (const auto &[time, key] : timestampKeyMap_)
      (*groups)[key] = 1;
    for (Key key : marginalizable)
      (*groups)[key] = 0;
    // CCOLAMD needs every group below the number of keys it orders (it
    // overruns its arrays otherwise). Those always include the new factors'
    // keys, so 3 of them make group 2 safe; an odometry step has 3.
    const KeySet newKeys = newFactors.keys();
    if (newKeys.size() >= 3)
      for (Key key : newKeys)
        if (auto it = groups->find(key); it != groups->end() && it->second)
          it->second = 2;
  }

  const auto additional =
      BayesTreeMarginalizationHelper<ISAM2>::gatherAdditionalKeysToReEliminate(
          isam_, marginalizable);
  isamResult_ = isam_.update(newFactors, newTheta, factorsToRemove, groups, {},
                             KeyList(additional.begin(), additional.end()));
  if (!marginalizable.empty()) {
    isam_.marginalizeLeaves(
        FastList<Key>(marginalizable.begin(), marginalizable.end()));
  }
  eraseKeyTimestampMap(marginalizable);
  return Result();
}

Localizer::Localizer() {
  ISAM2Params parameters;
  // parameters.relinearizeThreshold = 0.01;
  // parameters.relinearizeSkip = 1;
  // parameters.cacheLinearizedFactors = false;
  // parameters.enableDetailedResults = true;
  parameters.findUnusedFactorSlots = true;
  parameters.print();

  // TODO: make sure that timestamps in units of uS doesn't cause numerical
  // precision issues
  double lag = 5 * 1e6;
  // double lag = 2;
  smootherISAM2 = NewestLastSmoother(lag, parameters);

  // // And make sure to call optimize first to get values
  // TODO i killed maybe needed, idk
  // Optimize();
}

void Localizer::Reset(Pose3 wTr, SharedNoiseModel noise, uint64_t timeUs) {
  // Anchor graph using initial pose. I subtract one to make sure that we dont
  // add this time to the estimate map twice
  timeUs -= 1;

  currStateIdx = X(timeUs);

  smootherISAM2 = NewestLastSmoother(smootherISAM2.smootherLag(),
                                              smootherISAM2.params());

  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();
  odomDeltaInto.clear();
  warnedSnapping = false;

  graph.addPrior(currStateIdx, wTr, noise);
  currentEstimate.insert(currStateIdx, wTr);
  newTimestamps[currStateIdx] = timeUs;

  wTb_latest = wTr;

  currScaleKey = S(timeUs);
  currScaleTimeUs = timeUs;
  scale_latest = 1.0;
  graph.addPrior(currScaleKey, 1.0,
                 noiseModel::Isotropic::Sigma(1, kScalePriorSigma));
  currentEstimate.insert(currScaleKey, 1.0);
  newTimestamps[currScaleKey] = timeUs;
}

void Localizer::AddOdometry(OdometryObservation odom) {
  const Pose3 &poseDelta = odom.poseDelta;
  const SharedNoiseModel &odometryNoise = odom.odometryNoise;
  uint64_t timeUs = odom.timeUs;

  Key newStateIdx = X(timeUs);
  if (newStateIdx == currStateIdx) {
    // A twist over zero time can't be a factor (it would tie the state to
    // itself), and recording it would overwrite the real step into this state.
    std::println("Odometry repeats time {} - skipping", timeUs);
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
  // scale keys (s) sort before states (x); the oldest state is the first x
  const auto oldestState = isamTimestamps.lower_bound(X(0));

  if (oldestState == isamTimestamps.end()) {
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
  const Pose3 &robotTcamera = obs.robotTcamera;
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
        worldTbody_fac, robotTcamera, cameraCal, worldPcorners[i]);

    graph.addExpressionFactor(prediction, measurement, cornerNoise);
  }
  return true;
}

void Localizer::Optimize() {
  // fmt::println("Adding {} factors!", graph.size());
  // graph.print("New factors: ");
  // currentEstimate.print("New estimates: ");

  // {
  //   // Cull old vision measurements. Our times are ordered by key, which
  //   // just so happens to be X(timestamp, us)
  //   auto MAX_AGE = 30 * 1'000'000;
  //   auto min_time = currStateIdx - MAX_AGE;
  //   auto min_time_it = keyToTimestamp.lower_bound(min_time);

  //   // Prepare to remove all our culled factors
  //   for (auto it = keyToTimestamp.begin(); *it < *min_time_it; it++) {
  //     factorsToRemove.push_back(it->first);
  //     fmt::println("removing {}, {}", it->first, it->second);
  //   }
  //   // And cull them from our map
  //   keyToTimestamp.erase(keyToTimestamp.begin(), min_time_it);
  // }

  smootherISAM2.update(graph, currentEstimate, newTimestamps, factorsToRemove);

  // reset the graph; isam wants to be fed factors to be -added-
  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();

  // Drop odometry deltas for states the smoother has marginalized out
  const auto &isamTimestamps = smootherISAM2.timestamps();
  const auto oldestState = isamTimestamps.lower_bound(X(0));
  if (oldestState != isamTimestamps.end())
    odomDeltaInto.erase(odomDeltaInto.begin(),
                        odomDeltaInto.lower_bound(oldestState->first));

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

  // 5 seconds of history
  auto start = currStateIdx - (5 * 1e6);

  std::vector<wpi::math::Pose3d> ret;
  ret.reserve(1000);
  // int i = -1;

  for (const Values::ConstKeyValuePair &estPair : result) {
    if (estPair.key < start)
      continue;

    // i++;
    // if (i % 4 != 0) // we currently have 250 states, lets reduce it to ~62
    //   continue;
    Pose3 est = estPair.value.cast<Pose3>();

    // auto rot = est.rotation().toQuaternion();
    // vector<double> poseEst{est.x(), est.y(), est.z(), rot.w(),
    //                             rot.x(), rot.y(), rot.z()};

    ret.emplace_back(wpi::math::Translation3d{wpi::units::meter_t{est.x()},
                                              wpi::units::meter_t{est.y()},
                                              wpi::units::meter_t{est.z()}},
                     wpi::math::Rotation3d{est.rotation().matrix()});
  }
  // fmt::println("i={}", i);

  return ret;
}
