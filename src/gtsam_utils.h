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
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/expressions.h>

#include <array>
#include <string>
#include <vector>

#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>

struct CameraVisionObservation {
  // Tag observation timestamp
  uint64_t timeUs;
  // ID of observed tag, to later index into layout map
  int tagID;
  // Detected tag corners, in "canonical" order
  std::vector<gtsam::Point2> corners;
  // Calibration of camera observing this
  // TODO: see if I can switch this to a shared-ptr, not sure if that's any
  // faster
  // TODO: maybe just unprojecting points to pinhole -1,1 would mean we could
  // get rid of this entirely?
  gtsam::Cal3_S2_ cameraCal;
  // Offset from robot kinematic center -> camera optical center
  gtsam::Pose3 robotTcamera;
  // Pixel noise in camera
  gtsam::SharedNoiseModel cameraNoise;
  // Which camera took this; frames from one camera share one estimated mount
  std::string cameraName;
  // Prior on that mount around robotTcamera (MountPriorNoise); null = the
  // default 1 deg / 1 cm
  gtsam::SharedNoiseModel mountNoise = nullptr;
};

struct OdometryObservation {
  uint64_t timeUs;
  gtsam::Pose3 poseDelta;
  gtsam::SharedNoiseModel odometryNoise;
};

template <typename T> struct Timestamped {
  uint64_t time;
  T value;
};

struct Pose3WithNoise {
  gtsam::Pose3 pose;
  gtsam::SharedNoiseModel noise;
};

gtsam::Pose3 Pose3dToGtsamPose3(wpi::math::Pose3d pose);
gtsam::Pose3 Transform3dToGtsamPose3(wpi::math::Transform3d pose);
wpi::math::Pose3d GtsamToFrcPose3d(gtsam::Pose3 pose);
// Diagonal Pose3 noise: rotation (rad) then translation (m) stdevs
gtsam::SharedNoiseModel MountPriorNoise(const std::array<double, 3> &rot,
                                        const std::array<double, 3> &trans);

gtsam::Point2_ PredictLandmarkImageLocation(gtsam::Pose3_ worldTbody_fac,
                                            gtsam::Pose3_ bodyPcamera,
                                            gtsam::Cal3_S2_ cameraCal,
                                            gtsam::Point3 worldPcorner);
