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

#include "camera_listener.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <print>

#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>

#include "TagModel.h"
#include "gtsam_utils.h"
#include <opencv2/calib3d.hpp>

using std::vector;
using namespace gtsam;

CameraListener::CameraListener(std::string rootTable, CameraConfig config)
    : config(config),
      tagSub(wpi::nt::NetworkTableInstance::GetDefault()
                 .GetStructArrayTopic<TagDetection>(
                     rootTable + wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                     config.subtableName + "/input/tags")
                 .Subscribe({},
                            {
                                .pollStorage = 100,
                                .periodic = kNtPeriodic,
                                .sendAll = true,
                                .keepDuplicates = true,
                            })),
      robotTcamSub(wpi::nt::NetworkTableInstance::GetDefault()
                       .GetStructTopic<wpi::math::Transform3d>(
                           rootTable +
                           wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                           config.subtableName + "/input/robotTcam")
                       .Subscribe({},
                                  {
                                      .pollStorage = 1,
                                      .periodic = kNtPeriodic,
                                      .sendAll = false,
                                      .keepDuplicates = false,
                                  })),
      pinholeIntrinsicsSub(
          wpi::nt::NetworkTableInstance::GetDefault()
              .GetDoubleArrayTopic(
                  rootTable + wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                  config.subtableName + "/input/cam_intrinsics")
              .Subscribe({},
                         {
                             .pollStorage = 1,
                             .periodic = kNtPeriodic,
                             .sendAll = false,
                             .keepDuplicates = false,
                         })),
      measurementNoise(noiseModel::Isotropic::Sigma(2, config.pixelNoise)),
      seenTagsSub(wpi::nt::NetworkTableInstance::GetDefault()
                      .GetStructArrayTopic<TagDetection>(
                          rootTable +
                          wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                          config.subtableName + "/input/tags")
                      .Subscribe({},
                                 {
                                     .pollStorage = 100,
                                     .periodic = kNtPeriodic,
                                     .sendAll = true,
                                     .keepDuplicates = true,
                                 })),
      seenTagsPub(wpi::nt::NetworkTableInstance::GetDefault()
                      .GetStructArrayTopic<wpi::math::Pose3d>(
                          rootTable +
                          wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                          config.subtableName + "/output/seen_tags")
                      .Publish({
                          .periodic = kNtPeriodic,
                          .sendAll = true,
                          .keepDuplicates = true,
                      })),
      rejectedTagsPub(wpi::nt::NetworkTableInstance::GetDefault()
                          .GetStructArrayTopic<wpi::math::Pose3d>(
                              rootTable +
                              wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                              config.subtableName + "/output/rejected_tags")
                          .Publish({
                              .periodic = kNtPeriodic,
                              .sendAll = true,
                              .keepDuplicates = true,
                          })),
      cameraPosePub(wpi::nt::NetworkTableInstance::GetDefault()
                        .GetStructTopic<wpi::math::Pose3d>(
                            rootTable +
                            wpi::nt::NetworkTable::PATH_SEPARATOR_CHAR +
                            config.subtableName + "/output/camera_pose")
                        .Publish({
                            .periodic = kNtPeriodic,
                            .sendAll = true,
                            .keepDuplicates = true,
                        })) {}

bool CameraListener::ReadyToOptimize() {
  // Log only the first time in a row, the runner calls this every loop
  auto notReady = [this](std::string_view why) {
    if (!loggedNotReady) {
      std::println("Camera {}: {}, ignoring its tags until it is set",
                   config.subtableName, why);
      loggedNotReady = true;
    }
    return false;
  };

  // grab the latest camera cal
  const auto last_K = pinholeIntrinsicsSub.GetAtomic();
  // if not published, time will be zero
  if (last_K.time > 0) {
    // Update calibration!
    std::vector<double> K_ = last_K.value;
    if (K_.size() != 12) {
      return notReady(std::format("K of odd size {}", K_.size()));
    }
    // assume order is [fx fy cx cy] from NT
    auto newK = Cal3_S2{K_[0], K_[1],
                        0, // no skew
                        K_[2], K_[3]};
    if (!cameraK || !cameraK->equals(newK, 1e-6)) {
      cameraK = newK;
      if (cameraK_cv.has_value())
        cameraK_cv->release();
      if (distCoeffs_cv.has_value())
        distCoeffs_cv->release();

      cameraK_cv = cv::Mat::zeros(3, 3, CV_64F);
      cameraK_cv->at<double>(0, 0) = K_[0]; // fx
      cameraK_cv->at<double>(1, 1) = K_[1]; // fy
      cameraK_cv->at<double>(0, 2) = K_[2]; // cx
      cameraK_cv->at<double>(1, 2) = K_[3]; // cy
      cameraK_cv->at<double>(2, 2) = 1.0;

      distCoeffs_cv = cv::Mat::zeros(8, 1, CV_64F);
      for (int i = 0; i < 8; i++) {
        distCoeffs_cv->at<double>(i, 0) = K_[4 + i];
      }
      cameraK->print("New camera calibration");
    }
  }
  if (!cameraK) {
    return notReady("no intrinsics set");
  }

  // grab the latest robot-cam transform
  const auto last_rTc = robotTcamSub.GetAtomic();
  // if not published, time will be zero
  if (last_rTc.time == 0) {
    return notReady("no robot-cam set");
  }

  robotTcamera =
      Transform3dToGtsamPose3(last_rTc.value)
      // add transform to change from the wpilib/photon default (camera optical
      // axis along +x) to the standard from opencv (z along optical axis)
      /*
      We want:
      x in [0,-1,0]
      y in [0,0,-1]
      z in [1,0,0]
      */
      * Pose3{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.0, 0, 0.0}};

  if (loggedNotReady) {
    std::println("Camera {}: ready", config.subtableName);
    loggedNotReady = false;
  }
  return cameraK && robotTcamera;
}

void CameraListener::DiscardQueued() { tagSub.ReadQueue(); }

void CameraListener::QueueSeenTags() {
  const auto now = std::chrono::steady_clock::now();
  for (auto &frame : seenTagsSub.ReadQueue()) {
    lastSeenTime = frame.time;
    lastSeenArrival = now;
    seenFrames.push_back({frame.time, now, std::move(frame.value)});
  }
}

void CameraListener::PublishSeenTags(uint64_t processedUs,
                                     const RejectedTags &rejectedTags) {
  const auto now = std::chrono::steady_clock::now();
  while (!seenFrames.empty()) {
    const auto &frame = seenFrames.front();
    const uint64_t timeUs = frame.time / 1000;
    if (timeUs > processedUs && now - frame.arrival < kSeenTagsMaxWait) {
      break;
    }
    std::vector<TagDetection> seen, refused;
    for (const auto &t : frame.tags) {
      const bool bad = rejectedTags.contains(
          {config.subtableName, timeUs, static_cast<int>(t.id)});
      (bad ? refused : seen).push_back(t);
    }
    // A frame delivered late can be older than the clear that beat it here;
    // stamp it 1 us (wpilog's resolution) after, or the clear would hide it
    int64_t time = frame.time;
    if (time <= lastClearTime) {
      time = lastClearTime += 1000;
    }
    seenTagsPub.Set(TagModel::SeenTagPoses(seen), time);
    rejectedTagsPub.Set(TagModel::SeenTagPoses(refused), time);
    seenTagsShown = true;
    seenFrames.pop_front();
  }

  // With no tag in view the robot may send nothing, and ReadQueue() skips
  // empty struct arrays anyway, so only a timeout can tell the tags are gone
  if (seenTagsShown && seenFrames.empty() &&
      now - lastSeenArrival >= kSeenTagsClear) {
    lastClearTime = std::max(
        lastClearTime + 1000,
        lastSeenTime + std::chrono::nanoseconds{kSeenTagsClear}.count());
    seenTagsPub.Set({}, lastClearTime);
    rejectedTagsPub.Set({}, lastClearTime);
    seenTagsShown = false;
  }
}

void CameraListener::PublishCameraPose(const wpi::math::Pose3d &worldTbody,
                                       int64_t time) {
  const auto robotTcam = robotTcamSub.GetAtomic();
  if (robotTcam.time == 0) {
    return;
  }
  cameraPosePub.Set(worldTbody.TransformBy(robotTcam.value), time);
}

std::vector<CameraVisionObservation> CameraListener::Update() {
  const auto tags = tagSub.ReadQueue();

  std::vector<CameraVisionObservation> ret;
  ret.reserve(tags.size());
  rejected = 0;

  // For each tag-array in the queue
  for (const auto &tarr : tags) {
    // For each tag in this tag array
    for (const auto &t : tarr.value) {
      // Each corner becomes a factor: NaNs would make every optimize throw
      if (!std::ranges::all_of(t.corners, [](const auto &c) {
            return std::isfinite(c.first) && std::isfinite(c.second);
          })) {
        std::println("Camera {}: dropping tag {} with non-finite corners",
                     config.subtableName, t.id);
        rejected++;
        continue;
      }
      vector<cv::Point2f> cvCornersIn;
      vector<cv::Point2f> cvCornersOut;
      cvCornersIn.reserve(4);
      for (const auto &c : t.corners) {
        // std::println("ID: {}, Corner: {}, {}", t.id, c.first, c.second);
        cvCornersIn.emplace_back(
            std::move(cv::Point2f{(float)c.first, (float)c.second}));
      }
      // undistort the corners
      if (!cameraK_cv.has_value() || !distCoeffs_cv.has_value()) {
        std::println("Camera {}: no camera calibration set?",
                     config.subtableName);
        continue;
      }
      cv::undistortImagePoints(cvCornersIn, cvCornersOut, *cameraK_cv,
                               *distCoeffs_cv);
      vector<Point2> cornersForGtsam;
      cornersForGtsam.reserve(4);
      for (const auto &c : cvCornersOut) {
        cornersForGtsam.emplace_back(c.x, c.y);
        // std::println("Undistorted corner: {}, {}", c.x, c.y);
      }

      // NT timestamps are ns since WPILib 2027; the localizer keys on us
      ret.emplace_back(tarr.time / 1000, t.id, cornersForGtsam, *cameraK,
                       *robotTcamera, measurementNoise, config.subtableName);
    }
  }

  return ret;
}
