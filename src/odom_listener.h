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

#include <gtsam/linear/NoiseModel.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Twist3d.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>

#include "TagDetectionStruct.h"
#include "config.h"
#include "gtsam_utils.h"

// Per-step odometry stdevs [rx ry rz tx ty tz]: sigma^2 = floor^2 +
// k^2 * |motion|, |motion| = the step's rotation angle / translation distance.
::gtsam::Vector6 OdomSigmas(const LocalizerConfig &config,
                            const wpi::math::Twist3d &twist);

class OdomListener {
public:
  explicit OdomListener(LocalizerConfig config);

  std::vector<OdometryObservation> Update();

private:
  wpi::nt::StructSubscriber<wpi::math::Twist3d> odomSub;
  // Optional: robot-side slip detector's translation noise multiplier per
  // odom step, keyed by the twist's NT timestamp
  wpi::nt::DoubleSubscriber slipSub;
  std::map<int64_t, double> slipScales;

  LocalizerConfig config;
  ::gtsam::SharedNoiseModel priorNoise;

  std::optional<Timestamped<Pose3WithNoise>> newPriorPose;
};
