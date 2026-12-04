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

#include <gtest/gtest.h>

#include <cmath>

#include "config.h"
#include "odom_listener.h"

using units::meter_t;
using units::radian_t;

static LocalizerConfig FloorOnly() {
  LocalizerConfig c;
  c.rotNoise = {0.01, 0.02, 0.03};
  c.transNoise = {0.004, 0.005, 0.006};
  return c;
}

static frc::Twist3d Twist(double dx, double dy, double dz, double rx,
                          double ry, double rz) {
  return frc::Twist3d{meter_t{dx},  meter_t{dy},  meter_t{dz},
                      radian_t{rx}, radian_t{ry}, radian_t{rz}};
}

static void ExpectFloor(const LocalizerConfig &c, const gtsam::Vector6 &s) {
  for (int i = 0; i < 3; i++) {
    EXPECT_DOUBLE_EQ(s[i], c.rotNoise[i]);
    EXPECT_DOUBLE_EQ(s[i + 3], c.transNoise[i]);
  }
}

TEST(OdomNoiseTest, ZeroCoefficientsGiveFloor) {
  auto c = FloorOnly();
  ExpectFloor(c, OdomSigmas(c, Twist(0.08, -0.03, 0, 0.01, 0, 0.2)));
}

TEST(OdomNoiseTest, StationaryGivesFloor) {
  auto c = FloorOnly();
  c.rotNoisePerRadian = {0.02, 0.02, 0.02};
  c.transNoisePerMeter = {0.05, 0.05, 0.05};
  ExpectFloor(c, OdomSigmas(c, Twist(0, 0, 0, 0, 0, 0)));
}

TEST(OdomNoiseTest, GrowsWithMotion) {
  auto c = FloorOnly();
  c.rotNoisePerRadian = {0.01, 0.02, 0.03};
  c.transNoisePerMeter = {0.03, 0.04, 0.05};
  // 3-4-0 translation -> 5 m; 0-0.6-0.8 rotation -> 1 rad
  auto s = OdomSigmas(c, Twist(3, 4, 0, 0, 0.6, 0.8));
  for (int i = 0; i < 3; i++) {
    EXPECT_DOUBLE_EQ(s[i], std::hypot(c.rotNoise[i], c.rotNoisePerRadian[i]));
    EXPECT_DOUBLE_EQ(s[i + 3],
                     std::hypot(c.transNoise[i], c.transNoisePerMeter[i] * 5));
  }
  // more motion -> strictly more noise; translation doesn't leak into rotation
  auto big = OdomSigmas(c, Twist(6, 8, 0, 0, 0.6, 0.8));
  for (int i = 0; i < 3; i++) {
    EXPECT_DOUBLE_EQ(big[i], s[i]);
    EXPECT_GT(big[i + 3], s[i + 3]);
  }
}

TEST(OdomNoiseTest, ConfigParsesOptionalFields) {
  auto old = ParseConfig("test/resources/good_config.json");
  for (int i = 0; i < 3; i++) {
    EXPECT_EQ(old.rotNoisePerRadian[i], 0);
    EXPECT_EQ(old.transNoisePerMeter[i], 0);
  }

  auto c = ParseConfig("test/resources/odom_noise_config.json");
  EXPECT_DOUBLE_EQ(c.rotNoisePerRadian[2], 0.02);
  EXPECT_DOUBLE_EQ(c.transNoisePerMeter[0], 0.03);
}
