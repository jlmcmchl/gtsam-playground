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

#include "config_listener.h"

#include <print>

#include <wpi/nt/NetworkTableInstance.hpp>

// Stdev on every component (rad, rad, rad, m, m, m) of the pose prior the
// robot sends. It used to be implicit: a null noise model is unit sigma.
// ponytail: fixed; send the robot's own stdevs if a guess is ever that good.
constexpr double kPosePriorSigma = 1.0;

ConfigListener::ConfigListener(LocalizerConfig config)
    : layoutSub(
          wpi::nt::NetworkTableInstance::GetDefault()
              .GetStringTopic(config.rootTableName + "/input/tag_layout")
              .Subscribe({}, {.pollStorage = 1, .periodic = kNtPeriodic})),
      initialGuessSub(
          wpi::nt::NetworkTableInstance::GetDefault()
              .GetStructTopic<wpi::math::Pose3d>(config.rootTableName +
                                                 "/input/pose_initial_guess")
              .Subscribe({}, {
                                 .pollStorage = 1,
                                 .periodic = kNtPeriodic,
                                 .sendAll = true,
                                 .keepDuplicates = true,
                             })) {}

std::optional<std::vector<wpi::fields::FieldTag>>
ConfigListener::NewTagLayout() {
  const auto newLayouts = layoutSub.ReadQueue();
  if (newLayouts.size()) {
    wpi::util::json json =
        wpi::util::json::parse_or_throw(newLayouts.back().value);
    // WPILib 2027 fields JSON keeps tags under "field-tags"; also accept the
    // pre-2027 AprilTagFieldLayout JSON ("tags"), whose entries are the same.
    const char *key = json.contains("field-tags") ? "field-tags" : "tags";
    std::vector<wpi::fields::FieldTag> tags;
    for (const auto &tag : json.at(key).get_array()) {
      tags.push_back(tag.get<wpi::fields::FieldTag>());
    }
    return tags;
  }

  return std::nullopt;
}

std::optional<Timestamped<Pose3WithNoise>> ConfigListener::NewPosePrior() {
  const auto newGuesses = initialGuessSub.ReadQueue();
  rejected = 0;
  if (newGuesses.size()) {
    const gtsam::Pose3 pose = Pose3dToGtsamPose3(newGuesses.back().value);
    // A NaN prior makes the first optimize throw
    if (!pose.matrix().allFinite()) {
      std::println("Ignoring non-finite pose prior; waiting for a usable one");
      rejected = 1;
      return std::nullopt;
    }
    return Timestamped<Pose3WithNoise>{
        // NT timestamps are ns since WPILib 2027; the localizer keys on us
        static_cast<uint64_t>(newGuesses.back().time / 1000),
        {pose, gtsam::noiseModel::Isotropic::Sigma(6, kPosePriorSigma)}};
  }

  return std::nullopt;
}
