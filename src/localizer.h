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

#pragma once

#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/nonlinear/ExpressionFactorGraph.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/SmartProjectionPoseFactor.h>

#include <map>
#include <optional>
#include <print>
#include <string>
#include <utility>
#include <vector>

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/units/time.hpp>

#include "gtsam/slam/expressions.h"
#include "gtsam_utils.h"

// IncrementalFixedLagSmoother that has iSAM2 eliminate keys in time order:
// oldest first, newest last. See TimeOrderedSmoother::update.
class TimeOrderedSmoother : public gtsam::IncrementalFixedLagSmoother {
public:
  using IncrementalFixedLagSmoother::IncrementalFixedLagSmoother;
  // Hides (not overrides) the base update; call it on this type.
  Result update(const gtsam::NonlinearFactorGraph &newFactors,
                const gtsam::Values &newTheta,
                const KeyTimestampMap &timestamps,
                const gtsam::FactorIndices &factorsToRemove);

private:
  size_t updates_ = 0; // iSAM2 updates so far, to tell when it relinearizes
};

class Localizer {
  using Key = gtsam::Key;
  using SmartFactor = gtsam::SmartProjectionPoseFactor<gtsam::Cal3_S2>;
  using LandmarkMap = std::map<Key, SmartFactor::shared_ptr>;

public:
  // planarPrior: hold z/roll/pitch of every robot state near 0 (flat field)
  explicit Localizer(bool planarPrior = true);

  /**
   * Add a prior factor on the world->robot pose
   */
  void Reset(gtsam::Pose3 wTr, gtsam::SharedNoiseModel noise, uint64_t timeUs);

  void AddOdometry(OdometryObservation odom);

  bool AddTagObservation(CameraVisionObservation tagDetection);

  void Optimize();

  inline void Print(const std::string_view prefix = "") {
    std::println("{}", prefix);
    smootherISAM2.print();
    smootherISAM2.getISAM2().getFactorsUnsafe().print();
    smootherISAM2.calculateEstimate().print("Current estimate:");
  }

  inline Key GetCurrStateIdx() const { return currStateIdx; }
  inline uint64_t GetLastOdomTime() const { return latestOdomTime; }

  inline const gtsam::Pose3 GetLatestWorldToBody() const { return wTb_latest; }
  // Estimated odometry translation scale: true travel = scale * reported.
  inline double GetLatestOdomScale() const { return scale_latest; }

  gtsam::Matrix GetLatestMarginals() const;
  // standard deviations on rx ry rz tx ty tz
  gtsam::Vector6 GetPoseComponentStdDevs() const;

  const std::vector<wpi::math::Pose3d> GetPoseHistory() const;

  // Each camera's estimated mount: camera name -> (robotTcam its chain is
  // anchored on, estimated robotTcam). Only cameras whose current mount key is
  // in the smoother.
  std::map<std::string, std::pair<gtsam::Pose3, gtsam::Pose3>>
  GetMountEstimates() const;

protected:
  // New factor graph to add to our smoother at the next call to Optimize()
  gtsam::ExpressionFactorGraph graph{};
  // New inital guesses to add to our smoother at the next call to Optimize()
  gtsam::Values currentEstimate{};
  // New state timestamps to add to our smoother at the next call to Optimize()
  gtsam::FixedLagSmoother::KeyTimestampMap newTimestamps{};
  // Factors to delete
  gtsam::FactorIndices factorsToRemove{};

  // Odometry delta leading into each state: key -> (previous key, prevTkey).
  // Used to interpolate vision observations between odometry states.
  std::map<Key, std::pair<Key, gtsam::Pose3>> odomDeltaInto{};
  // Each camera's robot->camera mount is a graph variable, anchored by a prior
  // on the configured robotTcam. One static key tied to every vision state
  // made each marginalization re-eliminate most of the window (2.3x CPU), so
  // like a bias state it is a chain: a new key every kMountStepUs, joined to
  // the last by a near-rigid BetweenFactor, so old keys marginalize along with
  // their poses. A changed robotTcam starts a new chain with a new prior (at
  // most once per kMountStepUs; see MountFor()).
  struct CameraMount {
    Key key;                 // current key in the chain
    gtsam::Pose3 configured; // robotTcam the prior was anchored on
    uint64_t sinceUs;        // when key was added
    uint64_t anchoredUs;     // when this chain started
  };
  std::map<std::string, CameraMount> cameraMounts{};
  uint64_t nextCameraKey = 0;

  // Planar prior on a robot state, if enabled
  void AddPlanarPrior(Key state, const gtsam::Pose3 &guess);
  // The oldest robot state in the smoother, (key, time), if there is one.
  // Mount (C) and scale (s) keys sort before every robot state (x) in its
  // timestamp map.
  std::optional<std::pair<Key, double>> OldestState() const;
  // A new mount key, initialized to `initial` and stamped at timeUs
  Key NewMountKey(const gtsam::Pose3 &initial, uint64_t timeUs);
  // robot->camera for a frame from cameraName that reports robotTcam; starts
  // or re-anchors the camera's mount chain as needed, with priorNoise
  gtsam::Pose3_ MountFor(const std::string &cameraName,
                         const gtsam::Pose3 &robotTcam,
                         const gtsam::SharedNoiseModel &priorNoise);
  // Whether each robot state gets kPlanarNoise (config planarPrior)
  bool planarPrior;
  // Whether we've logged falling back to nearest-state snapping since Reset()
  bool warnedSnapping = false;

  // ISAM-backed fixed-lag smoother. Will marginalize out states older then a
  // given lag.
  TimeOrderedSmoother smootherISAM2;

  // Current "tip" world->body estimate
  gtsam::Pose3 wTb_latest;
  uint64_t latestOdomTime;

  // Odometry translation scale (wheel wear, tread). One key per
  // kScaleKeyPeriodUs, chained by a random walk; S(time of first use). Kept
  // across Reset.
  Key currScaleKey;
  uint64_t currScaleTimeUs;
  double scale_latest = 1.0;

  // keep track of our current state. State is encoded as X(uS since epoch).
  // the Key class uses the lower 56 bits for the index, and top 8 for symbol
  // 2^(64−8)÷10^6÷60÷60÷24÷365 = 2284 years, so as long as we use a sane epoch
  // we're good. This will only work on 64-bit machines, but oh well. big shame.
  Key currStateIdx;
};
