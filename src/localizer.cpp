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

#include "TagModel.h"
#include "gtsam/nonlinear/Expression.h"

using namespace gtsam;
using symbol_shorthand::X;

constexpr int NUM_CORNERS = 4;
// States older than this (timestamps are us) are marginalized out; frames
// older than the window are dropped.
// ponytail: fixed; make it config if a robot needs a longer vision delay.
constexpr double kSmootherLagUs = 5e6;

// iSAM2 relinearizes a state once its pending step exceeds this (rad or m).
// Cauchy weights only change when a factor is relinearized, so this is also
// how far the estimate must move before frames are reweighted.
constexpr double kRelinearizeThreshold = 0.1;
// After a Reset the estimate may be metres off, and frames weighted against
// it get almost no weight. Relinearize on every update (plus extra updates
// per pass) until this many frames are in and the estimate has settled;
// checking only every 10th update locked in a guess 1.5 m / 0.2 rad off
// (#44). Not always: reweighting that often also reweights a consistent
// wrong-ID tag back in (RejectsPersistentWrongTag), and a threshold of 0.01
// does the same (2.3 m off there).
constexpr int kConvergeFrames = 20;
constexpr int kMaxExtraUpdates = 3;
constexpr size_t kRelinearizeSkip = 10; // iSAM2 default, once converged

Localizer::Localizer() {
  IncrementalFixedLagSmootherParams parameters;
  parameters.isam2.findUnusedFactorSlots = true;
  // The newestKeysLast default (borglab/gtsam#2922) raised our update p90
  // from ~1 ms to ~10 ms (likely because tag factors hit past poses, which
  // it then pulls into the root). Keep the old ordering.
  parameters.newestKeysLast = false;
  parameters.isam2.relinearizeThreshold = kRelinearizeThreshold;
  parameters.isam2.relinearizeSkip = kRelinearizeSkip;
  parameters.isam2.print();

  smootherISAM2 = IncrementalFixedLagSmoother(kSmootherLagUs, parameters);
}

void Localizer::Reset(Pose3 wTr, SharedNoiseModel noise, uint64_t timeUs) {
  // Anchor graph using initial pose. I subtract one to make sure that we dont
  // add this time to the estimate map twice
  timeUs -= 1;

  currStateIdx = X(timeUs);

  // smootherParams(), not params(): params() is only the iSAM2 part and would
  // silently restore newestKeysLast = true.
  smootherISAM2 = IncrementalFixedLagSmoother(smootherISAM2.smootherLag(),
                                              smootherISAM2.smootherParams());

  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();
  odomDeltaInto.clear();
  warnedSnapping = false;
  framesSinceReset = 0;
  converging = true;

  graph.addPrior(currStateIdx, wTr, noise);
  currentEstimate.insert(currStateIdx, wTr);
  newTimestamps[currStateIdx] = timeUs;

  wTb_latest = wTr;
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

  // Add an odometry pose delta from our last state to our new one
  graph.emplace_shared<BetweenFactor<Pose3>>(currStateIdx, newStateIdx,
                                             poseDelta, odometryNoise);

  // And get initial guess just by composing previous pose
  wTb_latest = wTb_latest.transformPoseFrom(poseDelta);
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

  if (isamTimestamps.empty()) {
    // in practice, are timestamps that hit this point reusable in the future?
    // std::cerr << "No isam history yet - skipping" << std::endl;
    std::println("No isam history yet - skipping");
    return false;
  }

  if (obs.timeUs < isamTimestamps.begin()->second) {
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
  // linearized, normally on insertion at the current estimate; see
  // kConvergeFrames for after a Reset, when the estimate may be far off.
  // ponytail: one fixed k; make it config if that bites.
  const auto cornerNoise = noiseModel::Robust::Create(
      noiseModel::mEstimator::Cauchy::Create(3.0), cameraNoise);

  for (size_t i = 0; i < NUM_CORNERS; i++) {
    // corner in image space
    Point2 measurement = corners[i];

    const auto prediction = PredictLandmarkImageLocation(
        worldTbody_fac, robotTcamera, cameraCal, worldPcorners[i]);

    graph.addExpressionFactor(prediction, measurement, cornerNoise);
  }
  framesSinceReset++;
  return true;
}

void Localizer::Optimize() {
  // iSAM2 keeps its params private; this one is only read per update.
  const_cast<ISAM2Params &>(smootherISAM2.getISAM2().params()).relinearizeSkip =
      converging ? 1 : kRelinearizeSkip;

  smootherISAM2.update(graph, currentEstimate, newTimestamps, factorsToRemove);

  if (converging) {
    // iSAM2 takes one Gauss-Newton step per update and relinearizes at the
    // start of the next. The node runs one pass per input, so finish the
    // step now rather than leave it published until more input arrives
    // (#49).
    for (int i = 0; i < kMaxExtraUpdates && RelinearizationPending(); i++)
      smootherISAM2.update();
    converging = framesSinceReset < kConvergeFrames || RelinearizationPending();
  }

  // reset the graph; isam wants to be fed factors to be -added-
  graph.resize(0);
  currentEstimate.clear();
  newTimestamps.clear();
  factorsToRemove.clear();

  // Drop odometry deltas for states the smoother has marginalized out
  const auto &isamTimestamps = smootherISAM2.timestamps();
  if (!isamTimestamps.empty())
    odomDeltaInto.erase(
        odomDeltaInto.begin(),
        odomDeltaInto.lower_bound(isamTimestamps.begin()->first));

  // And grab the estimate of only the latest pose (maximize laziness)
  // Cache for use with FK prediction when adding odom factors
  wTb_latest = smootherISAM2.calculateEstimate<Pose3>(currStateIdx);
}

bool Localizer::RelinearizationPending() const {
  for (const auto &[key, step] : smootherISAM2.getDelta())
    if (step.lpNorm<Eigen::Infinity>() >= kRelinearizeThreshold)
      return true;
  return false;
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
    if (estPair.key < start)
      continue;

    Pose3 est = estPair.value.cast<Pose3>();

    ret.emplace_back(wpi::math::Translation3d{wpi::units::meter_t{est.x()},
                                              wpi::units::meter_t{est.y()},
                                              wpi::units::meter_t{est.z()}},
                     wpi::math::Rotation3d{est.rotation().matrix()});
  }

  return ret;
}
