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

#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>

#include "TagDetectionStruct.h"
#include "config.h"
#include "gtsam_utils.h"

class CameraListener {
public:
  CameraListener(std::string rootTable, CameraConfig config);

  /**
   * If all required info (eg camera calibration, robot-cam offset) has been
   * recieved and we're ready to go
   */
  bool ReadyToOptimize();

  /**
   * Add all new camera observations to the localizer
   */
  std::vector<CameraVisionObservation> Update();

  // Detections the last Update() dropped as unusable
  size_t Rejected() const { return rejected; }

  /**
   * Drop queued tag detections (used while this camera isn't ready)
   */
  void DiscardQueued();

  /**
   * Publish the layout poses of the tags in each new frame to
   * output/seen_tags, stamped with the frame's time. Reads its own queue, so
   * it shows every frame the camera sent, used by the localizer or not.
   */
  void PublishSeenTags();

  /**
   * Publish field->camera (worldTbody * robotTcam) to output/camera_pose
   */
  void PublishCameraPose(const wpi::math::Pose3d &worldTbody, int64_t time);

private:
  size_t rejected = 0;
  // Whether we've already logged why this camera isn't ready, so the 10 ms
  // loop doesn't repeat it
  bool loggedNotReady = false;

  // Camera (pinhole) calibration coefficients
  std::optional<gtsam::Cal3_S2> cameraK;
  std::optional<cv::Mat> cameraK_cv;
  std::optional<cv::Mat> distCoeffs_cv;

  // Camera offset
  std::optional<::gtsam::Pose3> robotTcamera;

  CameraConfig config;

  // Tag detection messages
  wpi::nt::StructArraySubscriber<TagDetection> tagSub;
  // Robot->this particular camera
  wpi::nt::StructSubscriber<wpi::math::Transform3d> robotTcamSub;
  // Camera calibration; assume all pixel inputs are already undistorted
  wpi::nt::DoubleArraySubscriber pinholeIntrinsicsSub;

  ::gtsam::noiseModel::Isotropic::shared_ptr measurementNoise;

  // Second queue on input/tags, for output/seen_tags only
  wpi::nt::StructArraySubscriber<TagDetection> seenTagsSub;
  wpi::nt::StructArrayPublisher<wpi::math::Pose3d> seenTagsPub;
  wpi::nt::StructPublisher<wpi::math::Pose3d> cameraPosePub;
};
