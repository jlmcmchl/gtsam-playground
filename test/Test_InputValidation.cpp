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

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <wpi/math/geometry/struct/Pose3dStruct.hpp>
#include <wpi/math/geometry/struct/Transform3dStruct.hpp>
#include <wpi/math/geometry/struct/Twist3dStruct.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>

#include "camera_listener.h"
#include "config.h"
#include "config_listener.h"
#include "odom_listener.h"

using wpi::units::meter_t;
using wpi::units::radian_t;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

LocalizerConfig ConfigAt(const std::string &root) {
  LocalizerConfig c;
  c.rootTableName = root;
  c.rotNoise = {0.01, 0.01, 0.01};
  c.transNoise = {0.01, 0.01, 0.01};
  return c;
}

wpi::math::Twist3d Twist(double dx, double rz) {
  return {meter_t{dx}, 0_m, 0_m, 0_rad, 0_rad, radian_t{rz}};
}
} // namespace

// A gyro dropping out sends NaN yaw. A NaN factor makes ISAM2 throw on every
// update, so the step has to be dropped before it reaches the graph.
TEST(InputValidationTest, OdomListenerDropsNonFiniteTwist) {
  const auto c = ConfigAt("/validate_odom_nan");
  OdomListener listener{c};
  auto pub = wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStructTopic<wpi::math::Twist3d>(c.rootTableName +
                                                     "/input/odom_twist")
                 .Publish({.sendAll = true, .keepDuplicates = true});
  pub.Set(Twist(0.01, 0), 1000);
  pub.Set(Twist(0.01, kNaN), 2000);
  pub.Set(Twist(std::numeric_limits<double>::infinity(), 0), 3000);
  pub.Set(Twist(0.01, 0), 4000);

  const auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 2u);
  EXPECT_EQ(obs[0].timeUs, 1u);
  EXPECT_EQ(obs[1].timeUs, 4u);
  EXPECT_EQ(listener.Rejected(), 2u);

  // The count is per Update()
  pub.Set(Twist(0.01, 0), 5000);
  EXPECT_EQ(listener.Update().size(), 1u);
  EXPECT_EQ(listener.Rejected(), 0u);
}

// A finite but impossible step (a units bug, a wheel encoder glitch) doesn't
// throw: without a bound it is published and becomes the reset seed.
TEST(InputValidationTest, OdomListenerDropsImpossibleStep) {
  const auto c = ConfigAt("/validate_odom_bound");
  OdomListener listener{c};
  auto pub = wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStructTopic<wpi::math::Twist3d>(c.rootTableName +
                                                     "/input/odom_twist")
                 .Publish({.sendAll = true, .keepDuplicates = true});
  pub.Set(Twist(1e200, 0), 1000);
  pub.Set(Twist(0, 100), 2000);
  pub.Set(Twist(0.1, 0.1), 3000);

  const auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].timeUs, 3u);
  EXPECT_EQ(listener.Rejected(), 2u);
}

// Corners go straight into factors; NaN ones make ISAM2 throw. (The NT struct
// always carries exactly 4 corners, so there is no count to check.)
TEST(InputValidationTest, CameraListenerDropsNonFiniteCorners) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/validate_cam";
  CameraListener listener{root, {"cam", 1.0}};

  auto intrinsics =
      inst.GetDoubleArrayTopic(root + "/cam/input/cam_intrinsics").Publish();
  auto robotTcam =
      inst.GetStructTopic<wpi::math::Transform3d>(root + "/cam/input/robotTcam")
          .Publish();
  auto tags = inst.GetStructArrayTopic<TagDetection>(root + "/cam/input/tags")
                  .Publish({.sendAll = true, .keepDuplicates = true});
  intrinsics.Set(
      std::vector<double>{700, 700, 480, 360, 0, 0, 0, 0, 0, 0, 0, 0});
  robotTcam.Set({});
  ASSERT_TRUE(listener.ReadyToOptimize());

  const TagDetection good{1, {{10, 10}, {20, 10}, {20, 20}, {10, 20}}};
  const TagDetection nanCorner{2, {{10, 10}, {kNaN, 10}, {20, 20}, {10, 20}}};
  const TagDetection infCorner{3,
                               {{10, 10}, {20, 10}, {20, INFINITY}, {10, 20}}};
  tags.Set(std::vector<TagDetection>{good, nanCorner, infCorner}, 1000);

  const auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_EQ(obs[0].tagID, 1);
  EXPECT_EQ(listener.Rejected(), 2u);
}

// A NaN prior makes the first optimize throw. The robot sends the prior once,
// so the node must survive it (and say so) rather than crash.
TEST(InputValidationTest, ConfigListenerDropsNonFinitePrior) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const auto c = ConfigAt("/validate_prior");
  ConfigListener listener{c};
  auto prior = inst.GetStructTopic<wpi::math::Pose3d>(
                       c.rootTableName + "/input/pose_initial_guess")
                   .Publish();

  prior.Set(wpi::math::Pose3d{meter_t{kNaN}, 0_m, 0_m, {}}, 1000);
  EXPECT_FALSE(listener.NewPosePrior());
  EXPECT_EQ(listener.Rejected(), 1u);

  prior.Set(wpi::math::Pose3d{1_m, 0_m, 0_m, {}}, 2000);
  const auto ok = listener.NewPosePrior();
  ASSERT_TRUE(ok);
  EXPECT_DOUBLE_EQ(ok->value.pose.x(), 1.0);
  EXPECT_EQ(listener.Rejected(), 0u);
}
