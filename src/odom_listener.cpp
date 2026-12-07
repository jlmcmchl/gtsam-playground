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

#include "odom_listener.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <print>

#include <wpi/nt/NetworkTableInstance.hpp>

#include "gtsam_utils.h"

using std::vector;
using namespace gtsam;

Vector6 OdomSigmas(const LocalizerConfig &config,
                   const wpi::math::Twist3d &twist) {
  const double angle = std::hypot(twist.rx.to<double>(), twist.ry.to<double>(),
                                  twist.rz.to<double>());
  const double dist = std::hypot(twist.dx.to<double>(), twist.dy.to<double>(),
                                 twist.dz.to<double>());
  Vector6 sigmas;
  for (int i = 0; i < 3; i++) {
    sigmas[i] = std::hypot(config.rotNoise[i],
                           config.rotNoisePerSqrtRadian[i] * std::sqrt(angle));
    sigmas[i + 3] =
        std::hypot(config.transNoise[i],
                   config.transNoisePerSqrtMeter[i] * std::sqrt(dist));
  }
  return sigmas;
}

OdomListener::OdomListener(LocalizerConfig config)
    : odomSub(wpi::nt::NetworkTableInstance::GetDefault()
                  .GetStructTopic<wpi::math::Twist3d>(config.rootTableName +
                                                      "/input/odom_twist")
                  .Subscribe({},
                             {
                                 .pollStorage = 100,
                                 .sendAll = true,
                                 .keepDuplicates = true,
                             })),
      slipSub(
          wpi::nt::NetworkTableInstance::GetDefault()
              .GetDoubleTopic(config.rootTableName + "/input/odom_slip_scale")
              .Subscribe(1.0,
                         {
                             .pollStorage = 100,
                             .sendAll = true,
                             .keepDuplicates = true,
                         })),
      config(config) {}

std::vector<OdometryObservation> OdomListener::Update() {
  const auto odom = odomSub.ReadQueue();
  // Read after the twists: the robot sets the scale before the twist, so every
  // twist read above already has its scale queued
  for (const auto &s : slipSub.ReadQueue()) {
    // NaN or inf (a detector dividing by zero) would reach the noise model,
    // and inf makes the optimizer throw and reset the smoother
    if (!std::isfinite(s.value)) {
      if (!loggedBadSlipScale) {
        std::println("Odometry: ignoring non-finite slip scale {} at {} us "
                     "(logged once)",
                     s.value, s.time / 1000);
        loggedBadSlipScale = true;
      }
      continue;
    }
    slipScales[s.time] = std::min(s.value, kMaxOdomSlipScale);
  }
  // Scales whose twist never came (twist topic dead or gated)
  if (!slipScales.empty()) {
    DropSlipScales(slipScales.rbegin()->first - kSlipScaleMaxAgeNs);
  }

  std::vector<OdometryObservation> ret;
  ret.reserve(odom.size());

  for (const auto &o : odom) {
    auto &twist = o.value;

    Vector6 eigenTwist;
    eigenTwist << twist.rx.to<double>(), twist.ry.to<double>(),
        twist.rz.to<double>(), twist.dx.to<double>(), twist.dy.to<double>(),
        twist.dz.to<double>();
    Pose3 odomPoseDelta = Pose3::Expmap(eigenTwist);

    // Wheels slipping (as the robot sees it): trust this step's translation
    // less. Rotation comes from the gyro and is left alone. No scale sent = 1.
    // ponytail: matched on the exact timestamp; a scale published at another
    // time (out of order, or set() without a timestamp) is dropped and logged.
    // Nearest-within-half-a-step matching if robots need it
    Vector6 sigmas = OdomSigmas(config, twist);
    if (auto s = slipScales.find(o.time); s != slipScales.end()) {
      sigmas.tail<3>() *= std::max(1.0, s->second);
      slipScales.erase(s);
    }
    // NT timestamps are ns since WPILib 2027; the localizer keys on us
    ret.emplace_back(o.time / 1000, odomPoseDelta,
                     noiseModel::Diagonal::Sigmas(sigmas));
  }
  // The robot sends a scale before its twist, so anything left at or before
  // the newest twist will never match
  if (!odom.empty()) {
    DropSlipScales(odom.back().time);
  }

  return ret;
}

void OdomListener::DropSlipScales(int64_t upTo) {
  const auto end = slipScales.upper_bound(upTo);
  const size_t dropped = std::distance(slipScales.begin(), end);
  if (dropped == 0) {
    return;
  }
  const size_t before = unmatchedSlipScales;
  unmatchedSlipScales += dropped;
  // Log when the count reaches 1, 10, 100, ...: a robot that never matches
  // is visible without flooding the log
  for (size_t p = 1; p <= unmatchedSlipScales; p *= 10) {
    if (before < p) {
      std::println("Odometry: {} slip scale(s) matched no twist so far (latest "
                   "at {} us); send each scale before its twist, with the "
                   "same timestamp",
                   unmatchedSlipScales, std::prev(end)->first / 1000);
      break;
    }
  }
  slipScales.erase(slipScales.begin(), end);
}
