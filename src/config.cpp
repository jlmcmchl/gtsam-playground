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

#include "config.h"

#include <format>
#include <print>
#include <string>
#include <system_error>

#include <wpi/util/MemoryBuffer.hpp>
#include <wpi/util/json.hpp>

// "a, b, c", like {:n}: libstdc++ before gcc 15 can't format ranges
template <typename Range> static std::string Join(const Range &range) {
  std::string out;
  for (const auto &v : range) {
    out += std::format("{}{}", out.empty() ? "" : ", ", v);
  }
  return out;
}

void LocalizerConfig::print(std::string_view prefix) {
  std::println(
      "{} root={}, rot={}, trans={}, rotPerSqrtRad={}, transPerSqrtM={}, "
      "planarPrior={}, cameras=[{}]",
      prefix, rootTableName, Join(rotNoise), Join(transNoise),
      Join(rotNoisePerSqrtRadian), Join(transNoisePerSqrtMeter), planarPrior,
      Join(cameras));
}

// Optional [x y z] array of non-negative (or, if positive, > 0) numbers;
// absent leaves out as is.
static void ParseOptionalCoeffs(const wpi::util::json &json, const char *key,
                                std::array<double, 3> &out,
                                bool positive = false) {
  if (!json.contains(key)) {
    return;
  }
  const auto &v = json.at(key);
  if (!v.is_array() || v.get_array().size() != 3) {
    throw std::runtime_error(
        std::format("Config: {} must be an array of 3 numbers", key));
  }
  for (size_t i = 0; i < 3; i++) {
    out[i] = v.at(i).get_number();
    if (positive ? !(out[i] > 0) : !(out[i] >= 0)) {
      throw std::runtime_error(
          std::format("Config: {} must be {}", key,
                      positive ? "positive" : "non-negative"));
    }
  }
}

// wpi::util::json has no get<std::array>; unpack [x y z] by hand.
static std::array<double, 3> ToArray3(const wpi::util::json &v) {
  return {v.at(0).get_number(), v.at(1).get_number(), v.at(2).get_number()};
}

LocalizerConfig ParseConfig(std::string_view path) {
  std::error_code ec;
  auto fileBuffer = wpi::util::MemoryBuffer::GetFile(path);
  if (!fileBuffer) {
    throw std::runtime_error(std::format("Cannot open file: {}", path));
  }

  auto chars = fileBuffer.value()->GetCharBuffer();
  wpi::util::json json =
      wpi::util::json::parse_or_throw({chars.data(), chars.size()});

  LocalizerConfig config{.rootTableName = json.at("rootTableName").get_string(),
                         .ntServerURI = json.at("ntServerURI").get_string(),
                         .rotNoise = ToArray3(json.at("rotNoise")),
                         .transNoise = ToArray3(json.at("transNoise"))};
  for (const auto &camera : json.at("cameras").get_array()) {
    config.cameras.push_back(camera.get<CameraConfig>());
  }
  ParseOptionalCoeffs(json, "rotNoisePerSqrtRadian",
                      config.rotNoisePerSqrtRadian);
  ParseOptionalCoeffs(json, "transNoisePerSqrtMeter",
                      config.transNoisePerSqrtMeter);
  if (json.contains("planarPrior")) {
    const auto &v = json.at("planarPrior");
    if (!v.is_bool()) {
      throw std::runtime_error("Config: planarPrior must be true or false");
    }
    config.planarPrior = v.get_bool();
  }
  return config;
}

void from_json(const wpi::util::json &json, CameraConfig &config) {
  config.subtableName = json.at("subtableName").get_string();
  config.pixelNoise = json.at("pixelNoise").get_number();
  ParseOptionalCoeffs(json, "mountRotNoise", config.mountRotNoise, true);
  ParseOptionalCoeffs(json, "mountTransNoise", config.mountTransNoise, true);
}
