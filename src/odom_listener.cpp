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
#include <numbers>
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
      config(config), priorNoise(noiseModel::Diagonal::Sigmas(
                          // initial guess stdev: rad,rad,rad,m, m, m
                          (Vector(6) << 1, 1, 1, 1, 1, 1).finished())) {}

// Largest odometry step accepted. Far beyond anything a robot does in one
// step (2 m in 20 ms is 100 m/s), but loose enough for a robot loop that
// stalls for a few hundred ms. Only meant to catch garbage (units bugs,
// encoder glitches) before it becomes the published pose and reset seed.
constexpr double kMaxOdomStepM = 2.0;
constexpr double kMaxOdomStepRad = std::numbers::pi;

std::vector<OdometryObservation> OdomListener::Update() {
  const auto odom = odomSub.ReadQueue();

  std::vector<OdometryObservation> ret;
  ret.reserve(odom.size());
  rejected = 0;

  for (const auto &o : odom) {
    auto &twist = o.value;

    // A NaN (e.g. a gyro dropping out) would make every optimize throw.
    // Checked per component: libstdc++'s 3-argument hypot() can return a
    // finite value for NaN or inf inputs.
    const double components[] = {twist.rx.to<double>(), twist.ry.to<double>(),
                                 twist.rz.to<double>(), twist.dx.to<double>(),
                                 twist.dy.to<double>(), twist.dz.to<double>()};
    const bool finite = std::ranges::all_of(
        components, [](double v) { return std::isfinite(v); });
    const double angle = std::hypot(
        twist.rx.to<double>(), twist.ry.to<double>(), twist.rz.to<double>());
    const double dist = std::hypot(twist.dx.to<double>(), twist.dy.to<double>(),
                                   twist.dz.to<double>());
    if (!finite || angle > kMaxOdomStepRad || dist > kMaxOdomStepM) {
      if (!loggedRejected) {
        std::println("Odometry: dropping unusable twist at {} us ({} m, {} "
                     "rad); logging again once it recovers",
                     o.time / 1000, dist, angle);
        loggedRejected = true;
      }
      rejected++;
      continue;
    }
    if (loggedRejected) {
      std::println("Odometry: usable again at {} us", o.time / 1000);
      loggedRejected = false;
    }

    Vector6 eigenTwist;
    eigenTwist << twist.rx.to<double>(), twist.ry.to<double>(),
        twist.rz.to<double>(), twist.dx.to<double>(), twist.dy.to<double>(),
        twist.dz.to<double>();
    Pose3 odomPoseDelta = Pose3::Expmap(eigenTwist);

    // NT timestamps are ns since WPILib 2027; the localizer keys on us
    ret.emplace_back(o.time / 1000, odomPoseDelta,
                     noiseModel::Diagonal::Sigmas(OdomSigmas(config, twist)));
  }

  return ret;
}
