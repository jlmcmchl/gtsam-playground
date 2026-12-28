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

#include <chrono>
#include <deque>
#include <optional>
#include <set>
#include <string>
#include <tuple>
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

// Tags the localizer refused: {camera, frame time in us, tag ID}
using RejectedTags = std::set<std::tuple<std::string, uint64_t, int>>;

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
   * Collect new frames for PublishSeenTags(). Call before Update(), so every
   * frame collected here is also in the queue Update() reads.
   */
  void QueueSeenTags();

  /**
   * Publish the layout poses of the tags in each queued frame, stamped with
   * the frame's time: those in rejectedTags to output/rejected_tags, the rest
   * to output/seen_tags. Frames newer than processedUs wait for the localizer,
   * but at most kSeenTagsMaxWait. Once the camera has sent nothing for
   * kSeenTagsClear, publishes empty lists so viewers stop drawing the last
   * tags.
   */
  void PublishSeenTags(uint64_t processedUs, const RejectedTags &rejectedTags);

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

  // Longest a frame waits for the localizer to judge its tags
  static constexpr std::chrono::milliseconds kSeenTagsMaxWait{250};
  // How long after a camera's last frame its tags are cleared. Just over NT's
  // default 100 ms period, so frames sent in batches of that don't flicker
  static constexpr std::chrono::milliseconds kSeenTagsClear{120};
  struct SeenFrame {
    int64_t time; // NT ns
    std::chrono::steady_clock::time_point arrival;
    std::vector<TagDetection> tags;
  };
  std::deque<SeenFrame> seenFrames;
  // Newest frame, and whether empty lists must still follow it
  int64_t lastSeenTime = 0;
  std::chrono::steady_clock::time_point lastSeenArrival;
  bool seenTagsShown = false;
  // Stamp of the last empty lists
  int64_t lastClearTime = 0;

  // Second queue on input/tags, for output/seen_tags and rejected_tags only
  wpi::nt::StructArraySubscriber<TagDetection> seenTagsSub;
  wpi::nt::StructArrayPublisher<wpi::math::Pose3d> seenTagsPub;
  wpi::nt::StructArrayPublisher<wpi::math::Pose3d> rejectedTagsPub;
  wpi::nt::StructPublisher<wpi::math::Pose3d> cameraPosePub;
};
