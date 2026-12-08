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

#include <array>
#include <format>
#include <numbers>
#include <print>
#include <string>
#include <vector>

#include <wpi/util/json.hpp>

struct CameraConfig {
  std::string subtableName;

  double pixelNoise;

  // Prior stdevs on the camera's estimated mount around its configured
  // robotTcam: roll/pitch/yaw (rad) and x/y/z (m). Optional, default 1 deg /
  // 1 cm per axis.
  std::array<double, 3> mountRotNoise{
      std::numbers::pi / 180, std::numbers::pi / 180, std::numbers::pi / 180};
  std::array<double, 3> mountTransNoise{0.01, 0.01, 0.01};
};

struct LocalizerConfig {
  // root NT path
  std::string rootTableName = "/gtsam_meme";
  std::string ntServerURI;

  // odometry noise factors
  std::array<double, 3> rotNoise;
  std::array<double, 3> transNoise;
  // optional random-walk growth with motion: each step adds k^2 * |motion| of
  // variance, so k is the stdev accumulated over 1 rad / 1 m, at any loop
  // rate. Units rad/sqrt(rad), m/sqrt(m). 0 = fixed per-step noise.
  std::array<double, 3> rotNoisePerSqrtRadian{};
  std::array<double, 3> transNoisePerSqrtMeter{};

  // cameras
  std::vector<CameraConfig> cameras;

  // Hold z/roll/pitch of every robot state near 0: a flat field, with the
  // robot frame on the floor. Optional, default true.
  bool planarPrior = true;

  void print(std::string_view prefix = "");
};

LocalizerConfig ParseConfig(std::string_view path);

void from_json(const wpi::util::json &json, CameraConfig &config);

// Print CameraConfigs using std::format
template <> struct std::formatter<CameraConfig> : formatter<string_view> {
  auto format(CameraConfig const &c, auto &ctx) const {
    // return formatter<string_view>::format(c.m_subtableName, ctx);
    return std::format_to(ctx.out(), "(name={}, pixel={})", c.subtableName,
                          c.pixelNoise);
  }
};
