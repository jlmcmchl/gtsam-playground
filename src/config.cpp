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

#include <fmt/format.h>
#include <fmt/ranges.h>

#include <system_error>

#include <wpi/MemoryBuffer.h>
#include <wpi/json.h>

void LocalizerConfig::print(std::string_view prefix) {
  fmt::println("{} root={}, rot={}, trans={}, rotPerSqrtRad={}, transPerSqrtM={}, "
               "cameras=[{}]",
               prefix, rootTableName, fmt::join(rotNoise, ", "),
               fmt::join(transNoise, ", "), fmt::join(rotNoisePerSqrtRadian, ", "),
               fmt::join(transNoisePerSqrtMeter, ", "), fmt::join(cameras, ", "));
}

// Optional [x y z] array of non-negative coefficients; absent leaves zeros.
static void ParseOptionalCoeffs(const wpi::json &json, const char *key,
                                std::array<double, 3> &out) {
  if (!json.contains(key)) {
    return;
  }
  const auto &v = json.at(key);
  if (!v.is_array() || v.size() != 3) {
    throw std::runtime_error(
        fmt::format("Config: {} must be an array of 3 numbers", key));
  }
  for (size_t i = 0; i < 3; i++) {
    out[i] = v.at(i).get<double>();
    if (!(out[i] >= 0)) {
      throw std::runtime_error(
          fmt::format("Config: {} must be non-negative", key));
    }
  }
}

LocalizerConfig ParseConfig(std::string_view path) {
  std::error_code ec;
  auto fileBuffer = wpi::MemoryBuffer::GetFile(path);
  if (!fileBuffer) {
    throw std::runtime_error(fmt::format("Cannot open file: {}", path));
  }

  wpi::json json = wpi::json::parse(fileBuffer.value()->GetCharBuffer());

  LocalizerConfig config{
      .rootTableName = json.at("rootTableName").get<std::string>(),
      .ntServerURI = json.at("ntServerURI").get<std::string>(),
      .rotNoise = json.at("rotNoise").get<std::array<double, 3>>(),
      .transNoise = json.at("transNoise").get<std::array<double, 3>>(),
      .cameras = json.at("cameras").get<std::vector<CameraConfig>>()};
  ParseOptionalCoeffs(json, "rotNoisePerSqrtRadian",
                      config.rotNoisePerSqrtRadian);
  ParseOptionalCoeffs(json, "transNoisePerSqrtMeter",
                      config.transNoisePerSqrtMeter);
  return config;
}

void from_json(const wpi::json &json, CameraConfig &config) {
  config.subtableName = json.at("subtableName").get<std::string>();
  config.pixelNoise = json.at("pixelNoise").get<double>();
}
