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
#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <wpi/math/geometry/struct/Twist3dStruct.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>

#include "config.h"
#include "odom_listener.h"

using wpi::units::meter_t;
using wpi::units::radian_t;

static LocalizerConfig FloorOnly() {
  LocalizerConfig c;
  c.rotNoise = {0.01, 0.02, 0.03};
  c.transNoise = {0.004, 0.005, 0.006};
  return c;
}

static LocalizerConfig WithCoeffs() {
  auto c = FloorOnly();
  c.rotNoisePerSqrtRadian = {0.01, 0.02, 0.03};
  c.transNoisePerSqrtMeter = {0.03, 0.04, 0.05};
  return c;
}

static wpi::math::Twist3d Twist(double dx, double dy, double dz, double rx,
                                double ry, double rz) {
  return wpi::math::Twist3d{meter_t{dx},  meter_t{dy},  meter_t{dz},
                            radian_t{rx}, radian_t{ry}, radian_t{rz}};
}

static void ExpectFloor(const LocalizerConfig &c, const gtsam::Vector6 &s) {
  for (int i = 0; i < 3; i++) {
    EXPECT_DOUBLE_EQ(s[i], c.rotNoise[i]);
    EXPECT_DOUBLE_EQ(s[i + 3], c.transNoise[i]);
  }
}

// Variance a step adds on top of the floor, per component
static gtsam::Vector6 ExcessVariance(const LocalizerConfig &c,
                                     const gtsam::Vector6 &s) {
  gtsam::Vector6 v;
  for (int i = 0; i < 3; i++) {
    v[i] = s[i] * s[i] - c.rotNoise[i] * c.rotNoise[i];
    v[i + 3] = s[i + 3] * s[i + 3] - c.transNoise[i] * c.transNoise[i];
  }
  return v;
}

TEST(OdomNoiseTest, ZeroCoefficientsGiveFloor) {
  auto c = FloorOnly();
  ExpectFloor(c, OdomSigmas(c, Twist(0.08, -0.03, 0, 0.01, 0, 0.2)));
}

TEST(OdomNoiseTest, StationaryGivesFloor) {
  auto c = WithCoeffs();
  ExpectFloor(c, OdomSigmas(c, Twist(0, 0, 0, 0, 0, 0)));
}

// sigma^2 = floor^2 + k^2 * |motion|. Non-unit motion so a wrong power of
// |motion| changes the answer.
TEST(OdomNoiseTest, VarianceGrowsLinearlyWithMotion) {
  auto c = WithCoeffs();
  // 0.3-0.4-0 translation -> 0.5 m; 0-0.15-0.2 rotation -> 0.25 rad
  auto v = ExcessVariance(c, OdomSigmas(c, Twist(0.3, 0.4, 0, 0, 0.15, 0.2)));
  for (int i = 0; i < 3; i++) {
    const double kr = c.rotNoisePerSqrtRadian[i];
    const double kt = c.transNoisePerSqrtMeter[i];
    EXPECT_NEAR(v[i], kr * kr * 0.25, 1e-15);
    EXPECT_NEAR(v[i + 3], kt * kt * 0.5, 1e-15);
  }
}

// The point of the model: noise added over a path doesn't depend on how many
// odometry updates it was split into (i.e. on loop rate).
TEST(OdomNoiseTest, AccumulatedNoiseIndependentOfLoopRate) {
  auto c = WithCoeffs();
  const auto whole =
      ExcessVariance(c, OdomSigmas(c, Twist(2, 1, 0, 0, 0, 1.5)));
  for (int n : {5, 50, 250}) {
    gtsam::Vector6 sum = gtsam::Vector6::Zero();
    for (int k = 0; k < n; k++) {
      sum += ExcessVariance(
          c, OdomSigmas(c, Twist(2.0 / n, 1.0 / n, 0, 0, 0, 1.5 / n)));
    }
    for (int i = 0; i < 6; i++) {
      EXPECT_NEAR(sum[i], whole[i], 1e-12) << "n=" << n << " i=" << i;
    }
  }
}

TEST(OdomNoiseTest, RotationAndTranslationIndependent) {
  auto c = WithCoeffs();
  auto base = OdomSigmas(c, Twist(0.1, 0, 0, 0, 0, 0.1));
  auto moreTrans = OdomSigmas(c, Twist(0.4, 0, 0, 0, 0, 0.1));
  auto moreRot = OdomSigmas(c, Twist(0.1, 0, 0, 0, 0, 0.4));
  for (int i = 0; i < 3; i++) {
    EXPECT_DOUBLE_EQ(moreTrans[i], base[i]);
    EXPECT_GT(moreTrans[i + 3], base[i + 3]);
    EXPECT_GT(moreRot[i], base[i]);
    EXPECT_DOUBLE_EQ(moreRot[i + 3], base[i + 3]);
  }
}

// The listener must attach the motion-dependent noise to each observation,
// not a shared fixed one. Uses NT locally (no server needed).
TEST(OdomNoiseTest, ListenerUsesPerTwistNoise) {
  auto c = WithCoeffs();
  c.rootTableName = "/odom_noise_test";
  OdomListener listener{c};
  auto pub = wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStructTopic<wpi::math::Twist3d>(c.rootTableName +
                                                     "/input/odom_twist")
                 .Publish({.sendAll = true, .keepDuplicates = true});
  const auto still = Twist(0, 0, 0, 0, 0, 0);
  const auto moving = Twist(0.08, 0, 0, 0, 0, 0.05);
  pub.Set(still, 1000);
  pub.Set(moving, 2000);

  auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 2u);
  const auto sigmas = [](const OdometryObservation &o) {
    auto d =
        std::dynamic_pointer_cast<gtsam::noiseModel::Diagonal>(o.odometryNoise);
    EXPECT_TRUE(d);
    return d ? gtsam::Vector6(d->sigmas()) : gtsam::Vector6::Zero();
  };
  EXPECT_TRUE(gtsam::assert_equal(OdomSigmas(c, still), sigmas(obs[0])));
  EXPECT_TRUE(gtsam::assert_equal(OdomSigmas(c, moving), sigmas(obs[1])));
  EXPECT_NEAR(obs[1].poseDelta.x(), 0.08, 1e-3);
}

// The optional slip scale multiplies only the translation sigmas of the twist
// with the same timestamp; twists without one keep their usual noise.
TEST(OdomNoiseTest, SlipScaleInflatesTranslationOnly) {
  auto c = WithCoeffs();
  c.rootTableName = "/odom_slip_test";
  OdomListener listener{c};
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  auto odom = inst.GetStructTopic<wpi::math::Twist3d>(c.rootTableName +
                                                      "/input/odom_twist")
                  .Publish({.sendAll = true, .keepDuplicates = true});
  auto slip = inst.GetDoubleTopic(c.rootTableName + "/input/odom_slip_scale")
                  .Publish({.sendAll = true, .keepDuplicates = true});
  const auto moving = Twist(0.08, 0, 0, 0, 0, 0.05);
  slip.Set(10, 1000);
  odom.Set(moving, 1000);
  odom.Set(moving, 2000);
  slip.Set(0.5, 3000); // below 1: ignored
  odom.Set(moving, 3000);

  auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 3u);
  const auto sigmas = [](const OdometryObservation &o) {
    return gtsam::Vector6(
        std::dynamic_pointer_cast<gtsam::noiseModel::Diagonal>(o.odometryNoise)
            ->sigmas());
  };
  gtsam::Vector6 expected = OdomSigmas(c, moving);
  EXPECT_TRUE(gtsam::assert_equal(expected, sigmas(obs[1])));
  EXPECT_TRUE(gtsam::assert_equal(expected, sigmas(obs[2])));
  expected.tail<3>() *= 10;
  EXPECT_TRUE(gtsam::assert_equal(expected, sigmas(obs[0])));
}

struct SlipPublishers {
  explicit SlipPublishers(const std::string &root)
      : odom(wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStructTopic<wpi::math::Twist3d>(root + "/input/odom_twist")
                 .Publish({.sendAll = true, .keepDuplicates = true})),
        slip(wpi::nt::NetworkTableInstance::GetDefault()
                 .GetDoubleTopic(root + "/input/odom_slip_scale")
                 .Publish({.sendAll = true, .keepDuplicates = true})) {}
  wpi::nt::StructPublisher<wpi::math::Twist3d> odom;
  wpi::nt::DoublePublisher slip;
};

static gtsam::Vector6 SigmasOf(const OdometryObservation &o) {
  return std::dynamic_pointer_cast<gtsam::noiseModel::Diagonal>(o.odometryNoise)
      ->sigmas();
}

// The robot is the source of the scale, and a NaN or inf from it (a detector
// dividing by zero) must not reach the noise model: inf makes the optimizer
// throw, which resets the smoother. Huge finite values are capped.
TEST(OdomNoiseTest, SlipScaleRejectsNonFiniteAndCapsHuge) {
  auto c = WithCoeffs();
  c.rootTableName = "/odom_slip_bad_test";
  OdomListener listener{c};
  SlipPublishers pub{c.rootTableName};
  const auto moving = Twist(0.08, 0, 0, 0, 0, 0.05);
  const double sent[] = {std::nan(""), INFINITY, -INFINITY, -5, 1e300, 1e6};
  for (int i = 0; i < 6; i++) {
    pub.slip.Set(sent[i], 1000 * (i + 1));
    pub.odom.Set(moving, 1000 * (i + 1));
  }

  auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 6u);
  const gtsam::Vector6 base = OdomSigmas(c, moving);
  for (int i = 0; i < 4; i++) {
    EXPECT_TRUE(gtsam::assert_equal(base, SigmasOf(obs[i]))) << "scale " << i;
  }
  gtsam::Vector6 capped = base;
  capped.tail<3>() *= kMaxOdomSlipScale;
  EXPECT_TRUE(gtsam::assert_equal(capped, SigmasOf(obs[4])));
  EXPECT_TRUE(gtsam::assert_equal(capped, SigmasOf(obs[5])));
}

// A scale that arrives after its twist was already used can't apply any more;
// it is dropped and counted rather than silently kept around.
TEST(OdomNoiseTest, LateSlipScaleIsCountedUnmatched) {
  auto c = WithCoeffs();
  c.rootTableName = "/odom_slip_late_test";
  OdomListener listener{c};
  SlipPublishers pub{c.rootTableName};
  const auto moving = Twist(0.08, 0, 0, 0, 0, 0.05);
  pub.odom.Set(moving, 1000);
  ASSERT_EQ(listener.Update().size(), 1u);
  pub.slip.Set(50, 1000);
  EXPECT_TRUE(listener.Update().empty());
  pub.slip.Set(10, 2000);
  pub.odom.Set(moving, 2000);

  auto obs = listener.Update();
  ASSERT_EQ(obs.size(), 1u);
  gtsam::Vector6 expected = OdomSigmas(c, moving);
  expected.tail<3>() *= 10;
  EXPECT_TRUE(gtsam::assert_equal(expected, SigmasOf(obs[0])));
  EXPECT_EQ(listener.UnmatchedSlipScales(), 1u);
  EXPECT_EQ(listener.PendingSlipScales(), 0u);
}

// Scales without twists (twist topic dead, or only sent while enabled) must
// not pile up.
TEST(OdomNoiseTest, SlipScalesWithoutTwistsArePruned) {
  auto c = WithCoeffs();
  c.rootTableName = "/odom_slip_prune_test";
  OdomListener listener{c};
  SlipPublishers pub{c.rootTableName};
  constexpr int64_t kStepNs = 20'000'000;
  for (int64_t i = 1; i <= 1000; i++) {
    pub.slip.Set(2, i * kStepNs);
    if (i % 10 == 0) {
      listener.Update();
    }
  }
  // Only the last kSlipScaleMaxAgeNs of scales are kept
  EXPECT_LE(listener.PendingSlipScales(),
            static_cast<size_t>(kSlipScaleMaxAgeNs / kStepNs + 1));
  EXPECT_GE(listener.UnmatchedSlipScales(), 900u);
}

// Writes a config with `extra` spliced into a known-good one
static std::string ConfigWith(const std::string &name,
                              const std::string &extra) {
  auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream f{path};
  f << R"({"rootTableName": "/t", "ntServerURI": "localhost", "cameras": [],
           "rotNoise": [0.01, 0.01, 0.01], "transNoise": [0.004, 0.004, 0.004])"
    << extra << "}";
  return path.string();
}

TEST(OdomNoiseTest, ConfigParsesOptionalFields) {
  auto old = ParseConfig("test/resources/good_config.json");
  for (int i = 0; i < 3; i++) {
    EXPECT_EQ(old.rotNoisePerSqrtRadian[i], 0);
    EXPECT_EQ(old.transNoisePerSqrtMeter[i], 0);
  }

  auto c = ParseConfig("test/resources/odom_noise_config.json");
  EXPECT_DOUBLE_EQ(c.rotNoisePerSqrtRadian[0], 0.005);
  EXPECT_DOUBLE_EQ(c.rotNoisePerSqrtRadian[2], 0.02);
  EXPECT_DOUBLE_EQ(c.transNoisePerSqrtMeter[1], 0.03);
}

TEST(OdomNoiseTest, ConfigRejectsBadCoefficients) {
  EXPECT_NO_THROW(ParseConfig(
      ConfigWith("ok.json", R"(, "transNoisePerSqrtMeter": [0, 0.02, 0.1])")));
  for (const char *bad : {
           R"(, "transNoisePerSqrtMeter": [0.02, 0.02, 0.02, 0.02])",
           R"(, "transNoisePerSqrtMeter": [0.02, 0.02])",
           R"(, "transNoisePerSqrtMeter": 0.02)",
           R"(, "rotNoisePerSqrtRadian": [0.01, -0.01, 0.01])",
       }) {
    EXPECT_THROW(ParseConfig(ConfigWith("bad.json", bad)), std::runtime_error)
        << bad;
  }
}
