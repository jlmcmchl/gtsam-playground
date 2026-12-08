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

#include <gtsam/linear/NoiseModel.h>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>

#include "TagDetectionStruct.h"
#include "config.h"

class Localizer;

/**
 * Set of topics to publish things to NT
 */
class DataPublisher {
public:
  DataPublisher(std::string rootTable, std::shared_ptr<Localizer> localizer);

  /**
   * Publish new data to NT
   */
  void Update();

  void UpdateStatus(bool readyToOptimize, bool hadIssue);

private:
  std::shared_ptr<Localizer> localizer;

  // field-robot optimized pose
  wpi::nt::StructPublisher<wpi::math::Pose3d> optimizedPosePub;
  // every state in the smoother window, oldest first, for plotting
  wpi::nt::StructArrayPublisher<wpi::math::Pose3d> trajectoryHistoryPub;
  // robot time (us) optimized_traj was last sent for
  std::optional<uint64_t> lastTrajTimeUs;
  // standard deviations on rx ry rz tx ty tz
  wpi::nt::DoubleArrayPublisher stdDevPub;
  // estimated odometry translation scale (true travel / reported)
  wpi::nt::DoublePublisher odomScalePub;
  // per camera, made on its first mount estimate: robotTcam_estimate and
  // robotTcam_correction (configured^-1 * estimate)
  std::map<std::string,
           std::pair<wpi::nt::StructPublisher<wpi::math::Transform3d>,
                     wpi::nt::StructPublisher<wpi::math::Transform3d>>>
      mountPubs;
  std::string rootTable;
  wpi::nt::BooleanPublisher readyToOptimizePub;
  wpi::nt::BooleanPublisher hadIssuePub;
};
