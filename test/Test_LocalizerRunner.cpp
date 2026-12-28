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
#include <memory>

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include <wpi/math/geometry/struct/Pose3dStruct.hpp>
#include <wpi/math/geometry/struct/Transform3dStruct.hpp>
#include <wpi/math/geometry/struct/Twist3dStruct.hpp>
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/GenericEntry.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>

#include <chrono>
#include <thread>

#include <wpi/fields/fields.hpp>

#include "localizer_runner.h"

// A configured camera that never publishes (unplugged, wrong name) must not
// stop the node from producing an estimate.
TEST(LocalizerRunnerTest, UnreadyCameraDoesNotBlock) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/runner_test";

  LocalizerConfig config;
  config.rootTableName = root;
  config.rotNoise = {0.01, 0.01, 0.01};
  config.transNoise = {0.01, 0.01, 0.01};
  // "missing" is listed first and never gets intrinsics or robotTcam
  config.cameras = {{"missing", 1.0}, {"present", 1.0}};
  LocalizerRunner runner(config);

  auto readySub =
      inst.GetBooleanTopic(root + "/output/ready_to_optimize").Subscribe(false);
  auto poseSub =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/output/optimized_pose")
          .Subscribe({});

  auto intrinsics =
      inst.GetDoubleArrayTopic(root + "/present/input/cam_intrinsics")
          .Publish();
  auto robotTcam = inst.GetStructTopic<wpi::math::Transform3d>(
                           root + "/present/input/robotTcam")
                       .Publish();
  auto prior =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/input/pose_initial_guess")
          .Publish();
  auto odom =
      inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
          .Publish({.keepDuplicates = true});

  intrinsics.Set(
      std::vector<double>{700, 700, 480, 360, 0, 0, 0, 0, 0, 0, 0, 0});
  robotTcam.Set({});
  prior.Set(wpi::math::Pose3d{}, 1'000'000'000);

  for (int64_t t = 1'020'000'000; t <= 1'100'000'000; t += 20'000'000) {
    odom.Set(wpi::math::Twist3d{0.01_m, 0_m, 0_m, 0_rad, 0_rad, 0_rad}, t);
    EXPECT_TRUE(runner.Update());
  }

  // Nothing new arrived: skip optimizing and publishing
  EXPECT_FALSE(runner.Update());

  EXPECT_TRUE(readySub.Get());
  const auto pose = poseSub.GetAtomic();
  ASSERT_NE(pose.time, 0);
  EXPECT_NEAR(pose.value.X().value(), 0.05, 1e-3);
}

// An optimizer exception must not kill the node: the runner restarts the
// smoother from the last published pose and keeps producing estimates.
// Input validation keeps NaNs out of the graph, so the failure is planted
// straight into the localizer.
TEST(LocalizerRunnerTest, RecoversFromOptimizerException) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/runner_recover_test";

  LocalizerConfig config;
  config.rootTableName = root;
  config.rotNoise = {0.01, 0.01, 0.01};
  config.transNoise = {0.01, 0.01, 0.01};
  auto localizer = std::make_shared<Localizer>();
  LocalizerRunner runner(config, localizer);

  auto issueSub =
      inst.GetBooleanTopic(root + "/output/had_issue").Subscribe(false);
  auto poseSub =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/output/optimized_pose")
          .Subscribe({});
  auto prior =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/input/pose_initial_guess")
          .Publish();
  auto odom =
      inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
          .Publish({.keepDuplicates = true});

  prior.Set(wpi::math::Pose3d{}, 1'000'000'000);
  int64_t t = 1'000'000'000;
  auto step = [&] {
    t += 20'000'000;
    odom.Set(wpi::math::Twist3d{0.01_m, 0_m, 0_m, 0_rad, 0_rad, 0_rad}, t);
    return runner.Update();
  };

  for (int i = 0; i < 5; i++)
    step();
  ASSERT_FALSE(issueSub.Get());

  // A NaN factor makes the linear system indeterminant inside ISAM2
  const double nan = std::nan("");
  localizer->AddOdometry({static_cast<uint64_t>(t / 1000 + 10'000),
                          gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(nan, 0, 0)),
                          gtsam::noiseModel::Isotropic::Sigma(6, 0.01)});
  EXPECT_FALSE(step());
  EXPECT_TRUE(issueSub.Get());

  for (int i = 0; i < 5; i++)
    EXPECT_TRUE(step());

  EXPECT_FALSE(issueSub.Get());
  const auto pose = poseSub.GetAtomic();
  EXPECT_EQ(pose.time, t + 999);
  // 5 steps before the failure, the failed step is dropped, 5 after
  EXPECT_NEAR(pose.value.X().value(), 0.10, 1e-3);
}

// Bad input is dropped and flagged, never published or used as a reset seed,
// and never crashes the node.
TEST(LocalizerRunnerTest, BadInputIsFlaggedNotFused) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/runner_bad_input_test";

  LocalizerConfig config;
  config.rootTableName = root;
  config.rotNoise = {0.01, 0.01, 0.01};
  config.transNoise = {0.01, 0.01, 0.01};
  LocalizerRunner runner(config);

  auto readySub =
      inst.GetBooleanTopic(root + "/output/ready_to_optimize").Subscribe(false);
  auto issueSub =
      inst.GetBooleanTopic(root + "/output/had_issue").Subscribe(false);
  auto poseSub =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/output/optimized_pose")
          .Subscribe({});
  auto prior =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/input/pose_initial_guess")
          .Publish();
  auto odom =
      inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
          .Publish({.keepDuplicates = true});

  // A NaN prior is ignored: still waiting for a usable one
  prior.Set(wpi::math::Pose3d{wpi::units::meter_t{std::nan("")}, 0_m, 0_m, {}},
            900'000'000);
  EXPECT_NO_THROW(runner.Update());
  EXPECT_TRUE(issueSub.Get());
  EXPECT_FALSE(readySub.Get());

  prior.Set(wpi::math::Pose3d{}, 1'000'000'000);
  int64_t t = 1'000'000'000;
  auto step = [&](wpi::units::meter_t dx) {
    t += 20'000'000;
    odom.Set(wpi::math::Twist3d{dx, 0_m, 0_m, 0_rad, 0_rad, 0_rad}, t);
    return runner.Update();
  };

  for (int i = 0; i < 5; i++)
    EXPECT_TRUE(step(0.01_m));
  EXPECT_FALSE(issueSub.Get());

  // Nothing usable arrived: nothing to optimize, but the drop is flagged
  EXPECT_FALSE(
      step(wpi::units::meter_t{std::numeric_limits<double>::infinity()}));
  EXPECT_TRUE(issueSub.Get());
  EXPECT_FALSE(step(wpi::units::meter_t{std::nan("")}));
  EXPECT_TRUE(issueSub.Get());

  for (int i = 0; i < 5; i++)
    EXPECT_TRUE(step(0.01_m));
  EXPECT_FALSE(issueSub.Get());
  EXPECT_NEAR(poseSub.Get().X().value(), 0.10, 1e-3);
}

// optimized_traj carries every state in the smoother window for plotting. It
// is ~250 poses (~14 KB), so it's throttled to 5 Hz of robot time rather than
// sent with every optimized_pose.
TEST(LocalizerRunnerTest, PublishesThrottledTrajectory) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/runner_traj_test";

  LocalizerConfig config;
  config.rootTableName = root;
  config.rotNoise = {0.01, 0.01, 0.01};
  config.transNoise = {0.01, 0.01, 0.01};
  LocalizerRunner runner(config);

  auto trajSub = inst.GetStructArrayTopic<wpi::math::Pose3d>(
                         root + "/output/optimized_traj")
                     .Subscribe({}, {.pollStorage = 20});
  auto prior =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/input/pose_initial_guess")
          .Publish();
  auto odom =
      inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
          .Publish({.keepDuplicates = true});

  prior.Set(wpi::math::Pose3d{}, 1'000'000'000);
  // 25 steps of 1 cm over 0.5 s
  for (int64_t t = 1'020'000'000; t <= 1'500'000'000; t += 20'000'000) {
    odom.Set(wpi::math::Twist3d{0.01_m, 0_m, 0_m, 0_rad, 0_rad, 0_rad}, t);
    ASSERT_TRUE(runner.Update());
  }

  const auto trajs = trajSub.ReadQueue();
  // at 1.02, 1.22 and 1.42 s
  ASSERT_EQ(trajs.size(), 3u);
  EXPECT_EQ(trajs.back().time, 1'420'000'000 + 999);
  // the prior's state plus the 21 odometry states up to 1.42 s, oldest first
  const auto &traj = trajs.back().value;
  ASSERT_EQ(traj.size(), 22u);
  EXPECT_NEAR(traj.front().X().value(), 0.0, 1e-3);
  EXPECT_NEAR(traj.back().X().value(), 0.21, 1e-3);
}

// config.planarPrior reaches the localizer: odometry that climbs 1 cm per step
// with no vision moves the published z only when the prior is off.
TEST(LocalizerRunnerTest, PlanarPriorFollowsConfig) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  for (const bool planarPrior : {true, false}) {
    const std::string root =
        std::string("/runner_planar_") + (planarPrior ? "on" : "off");
    LocalizerConfig config;
    config.rootTableName = root;
    config.rotNoise = {0.01, 0.01, 0.01};
    config.transNoise = {0.01, 0.01, 0.01};
    config.planarPrior = planarPrior;
    LocalizerRunner runner(config);

    auto poseSub =
        inst.GetStructTopic<wpi::math::Pose3d>(root + "/output/optimized_pose")
            .Subscribe({});
    auto prior = inst.GetStructTopic<wpi::math::Pose3d>(
                         root + "/input/pose_initial_guess")
                     .Publish();
    auto odom =
        inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
            .Publish({.keepDuplicates = true});

    prior.Set(wpi::math::Pose3d{}, 1'000'000'000);
    // 50 steps of 2 cm forward and 1 cm up
    for (int64_t t = 1'020'000'000; t <= 2'000'000'000; t += 20'000'000) {
      odom.Set(wpi::math::Twist3d{0.02_m, 0_m, 0.01_m, 0_rad, 0_rad, 0_rad}, t);
      ASSERT_TRUE(runner.Update());
    }

    const double z = poseSub.Get().Z().value();
    if (planarPrior)
      EXPECT_LT(std::abs(z), 0.1) << z;
    else
      EXPECT_NEAR(z, 0.5, 0.05) << z;
  }
}

// A tag the layout puts behind the camera goes to rejected_tags, not
// seen_tags; frames wait for the localizer; and both lists empty out once the
// camera goes quiet.
TEST(LocalizerRunnerTest, SplitsRejectedTagsAndClearsStaleOnes) {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  const std::string root = "/runner_seen_tags_test";
  const auto field =
      wpi::fields::GetField(wpi::fields::FieldId::FRC_2025_REEFSCAPE_WELDED);
  TagModel::SetLayout(field.GetTags());

  // Robot 2 m in front of tag 10, facing it, camera at the tag's height
  const auto tag = *field.GetTagPose(10);
  const auto camPose = tag.TransformBy(
      {{2_m, 0_m, 0_m}, wpi::math::Rotation3d{0_rad, 0_rad, 180_deg}});
  int behind = -1;
  for (const auto &t : field.GetTags()) {
    if (wpi::math::Pose3d{t.pose}.RelativeTo(camPose).X() < -1_m)
      behind = t.ID;
  }
  ASSERT_NE(behind, -1);

  LocalizerConfig config;
  config.rootTableName = root;
  config.rotNoise = {0.01, 0.01, 0.01};
  config.transNoise = {0.01, 0.01, 0.01};
  config.cameras = {{"cam", 1.0}};
  LocalizerRunner runner(config);

  auto seen = inst.GetStructArrayTopic<wpi::math::Pose3d>(
                      root + "/cam/output/seen_tags")
                  .Subscribe({});
  auto seenRaw =
      inst.GetTopic(root + "/cam/output/seen_tags").GenericSubscribe();
  auto rejected = inst.GetStructArrayTopic<wpi::math::Pose3d>(
                          root + "/cam/output/rejected_tags")
                      .Subscribe({});
  auto intrinsics =
      inst.GetDoubleArrayTopic(root + "/cam/input/cam_intrinsics").Publish();
  auto robotTcam =
      inst.GetStructTopic<wpi::math::Transform3d>(root + "/cam/input/robotTcam")
          .Publish();
  auto prior =
      inst.GetStructTopic<wpi::math::Pose3d>(root + "/input/pose_initial_guess")
          .Publish();
  auto odom =
      inst.GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
          .Publish({.keepDuplicates = true});
  auto tags = inst.GetStructArrayTopic<TagDetection>(root + "/cam/input/tags")
                  .Publish({.keepDuplicates = true});

  intrinsics.Set(
      std::vector<double>{700, 700, 480, 360, 0, 0, 0, 0, 0, 0, 0, 0});
  robotTcam.Set({{0_m, 0_m, camPose.Z()}, {}});
  prior.Set(
      wpi::math::Pose3d{camPose.X(), camPose.Y(), 0_m, camPose.Rotation()},
      1'000'000'000);
  odom.Set({}, 1'020'000'000);
  runner.Update();
  odom.Set({}, 1'040'000'000);
  runner.Update();

  const std::vector<std::pair<double, double>> corners{
      {451, 389}, {509, 389}, {509, 331}, {451, 331}};
  tags.Set(std::vector<TagDetection>{{10, corners}, {behind, corners}},
           1'050'000'000);
  // Newer than the odometry, so the localizer hasn't judged it yet
  runner.Update();
  EXPECT_EQ(seen.GetAtomic().time, 0);

  odom.Set({}, 1'060'000'000);
  runner.Update();
  ASSERT_EQ(seen.Get().size(), 1u);
  EXPECT_LT(seen.Get()[0].Translation().Distance(tag.Translation()).value(),
            1e-9);
  ASSERT_EQ(rejected.Get().size(), 1u);
  EXPECT_LT(rejected.Get()[0]
                .Translation()
                .Distance(field.GetTagPose(behind)->Translation())
                .value(),
            1e-9);

  std::this_thread::sleep_for(std::chrono::milliseconds{150});
  runner.Update();
  EXPECT_TRUE(seen.Get().empty());
  EXPECT_TRUE(rejected.Get().empty());
  // Generic: a struct array subscriber reports time 0 for an empty value
  EXPECT_EQ(seenRaw.Get().time(), 1'170'000'000);

  // A late frame stamped before that clear still shows, just after it
  tags.Set(std::vector<TagDetection>{{10, corners}}, 1'080'000'000);
  odom.Set({}, 1'090'000'000);
  runner.Update();
  EXPECT_EQ(seen.Get().size(), 1u);
  EXPECT_EQ(seenRaw.Get().time(), 1'170'001'000);
}
