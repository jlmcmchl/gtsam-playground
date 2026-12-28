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

#include <chrono>
#include <deque>
#include <limits>
#include <memory>
#include <print>
#include <thread>
#include <vector>

#include <wpi/nt/NetworkTableInstance.hpp>

#include "TagModel.h"
#include "camera_listener.h"
#include "config.h"
#include "config_listener.h"
#include "data_publisher.h"
#include "localizer.h"
#include "odom_listener.h"

using namespace std::chrono_literals;

class LocalizerRunner {
private:
  std::shared_ptr<Localizer> localizer;
  OdomListener odomListener;
  DataPublisher dataPublisher;
  ConfigListener configListener;
  std::vector<CameraListener> cameraListeners;
  std::deque<CameraVisionObservation> tooNewCameraObservations;

  bool gotInitialGuess = false;
  bool loggedNotReady = false;
  // Last estimate that optimized cleanly and was published; recovery restarts
  // from here.
  gtsam::Pose3 lastGoodPose;

public:
  // localizer: injected by tests; by default one built from config
  explicit LocalizerRunner(LocalizerConfig config,
                           std::shared_ptr<Localizer> localizer = nullptr)
      : localizer(localizer ? localizer
                            : std::make_shared<Localizer>(config.planarPrior)),
        odomListener{config},
        dataPublisher(config.rootTableName, this->localizer),
        configListener(config) {
    cameraListeners.reserve(config.cameras.size());
    for (const CameraConfig &camCfg : config.cameras) {
      cameraListeners.emplace_back(config.rootTableName, camCfg);
    }
  }

  uint64_t lastOdomTimestamp = 0;
  uint64_t lastPriorTime = 0;

  // Returns true if it optimized and published a new estimate. Nothing new
  // (no prior, odometry or tag factor) means nothing to optimize, so it skips.
  bool Update() {
    bool readyToOptimize = true;
    bool hadIssue = false;
    bool newFactors = false;
    RejectedTags rejectedTags;
    auto addTag = [&](const CameraVisionObservation &obs) {
      hadIssue |= !localizer->AddTagObservation(obs);
      if (localizer->LastTagBehindCamera()) {
        rejectedTags.emplace(obs.camera, obs.timeUs, obs.tagID);
      }
      newFactors = true;
    };

    // don't need to wait on this because there's a hardcoded default in
    // TagModel
    if (const auto layout = configListener.NewTagLayout()) {
      std::println("Got new tag layout");

      TagModel::SetLayout(*layout);

      // Reset initial guess tracking since we got a new layout and our factors
      // are technically now wrong. Handled before the prior so a prior that
      // arrives in the same update (e.g. both cached values on connect) is
      // kept.
      gotInitialGuess = false;
    }

    const auto prior = configListener.NewPosePrior();
    hadIssue |= configListener.Rejected() > 0;
    if (prior) {
      // if(!gotInitialGuess) {
      std::println("Got prior");
      lastPriorTime = prior->time;
      localizer->Reset(prior->value.pose, prior->value.noise, prior->time);
      lastGoodPose = prior->value.pose;
      hadIssue |= !TryOptimize(prior->time);
      lastOdomTimestamp = 0;
      gotInitialGuess = true;
      newFactors = true;
      tooNewCameraObservations.clear();
      // }
    }

    readyToOptimize &= gotInitialGuess;

    const auto odometry = odomListener.Update();
    hadIssue |= odomListener.Rejected() > 0;
    for (const auto &it : odometry) {
      if (it.timeUs < lastPriorTime) {
        std::println("Odom measurement before prior/pose reset, ignoring");
        continue;
      }
      lastOdomTimestamp = std::max(lastOdomTimestamp, it.timeUs);
      localizer->AddOdometry(it);
      newFactors = true;
    }

    readyToOptimize &= lastOdomTimestamp != 0;

    // localizer->Print("=========================\nAfter adding odometry
    // factors");

    // A camera that isn't configured yet (no intrinsics or robotTcam) is
    // skipped on its own; it must not hold back the other cameras or the
    // odometry-only estimate. Its frames are dropped: without calibration
    // they can't be used, and by the time it arrives they'd be stale.
    for (auto &cam : cameraListeners) {
      cam.QueueSeenTags();
      if (!cam.ReadyToOptimize()) {
        cam.DiscardQueued();
        continue;
      }

      if (readyToOptimize) {
        const auto observations = cam.Update();
        hadIssue |= cam.Rejected() > 0;
        for (const auto &it : observations) {
          if (it.timeUs < lastPriorTime) {
            std::println("Cam measurement before prior/pose reset, ignoring");
            continue;
          }

          if (it.timeUs > lastOdomTimestamp) {
            std::println("Camera observation is newer than last odometry, "
                         "skipping and saving for later");
            tooNewCameraObservations.push_back(it);
            continue;
          }
          addTag(it);
        }
      }
    }

    // check to see if we can process any in the backlog
    for (auto it = tooNewCameraObservations.begin();
         it != tooNewCameraObservations.end();) {
      if (it->timeUs <= lastOdomTimestamp) {
        std::println("Processing a camera observation from the backlog");
        addTag(*it);
        it = tooNewCameraObservations.erase(
            it); // erase() returns the next valid iterator
      } else {
        ++it; // Skip if still too new
      }
    }

    // Everything up to the last odometry has been through the localizer now.
    // When not ready it checks nothing, so don't hold frames back.
    for (auto &cam : cameraListeners) {
      cam.PublishSeenTags(readyToOptimize
                              ? lastOdomTimestamp
                              : std::numeric_limits<uint64_t>::max(),
                          rejectedTags);
    }

    dataPublisher.UpdateStatus(readyToOptimize, hadIssue);

    if (!readyToOptimize) {
      if (!loggedNotReady) {
        std::println("Not yet ready (see above) -- waiting for prior/odometry");
        loggedNotReady = true;
      }
      return false;
    }
    loggedNotReady = false;

    if (!newFactors) {
      return false;
    }

    // localizer->Print("=========================\nAfter adding vision
    // factors");

    if (!TryOptimize(lastOdomTimestamp)) {
      dataPublisher.UpdateStatus(true, true);
      return false;
    }
    const int64_t publishTime = dataPublisher.Update();
    const auto worldTbody = GtsamToFrcPose3d(localizer->GetLatestWorldToBody());
    for (auto &cam : cameraListeners) {
      cam.PublishCameraPose(worldTbody, publishTime);
    }
    wpi::nt::NetworkTableInstance::GetDefault().Flush();
    lastGoodPose = localizer->GetLatestWorldToBody();
    return true;
  }

private:
  // Optimizes, or on an optimizer exception restarts the smoother from the
  // last published pose, placed at resetTimeUs. Returns false if it restarted.
  //
  // Rethrowing used to kill the node, and the restarted node waits forever
  // for a prior the robot only sends once, so let vision pull it back in
  // instead. Not the latest estimate: if the solve diverged that's garbage.
  // Only Optimize() is guarded: a bug elsewhere should crash loudly, not
  // turn into a silent reset on every loop.
  bool TryOptimize(uint64_t resetTimeUs) {
    try {
      localizer->Optimize();
      return true;
    } catch (const std::exception &e) {
      std::println("Exception optimizing: {} -- restarting the smoother from "
                   "the last published pose, placed at {} us",
                   e.what(), resetTimeUs);
      // ponytail: drops the motion since the last publish (every loop that
      // failed in a row); the loose prior (same unit sigmas as a robot-sent
      // prior) covers it.
      localizer->Reset(lastGoodPose,
                       gtsam::noiseModel::Isotropic::Sigma(6, 1.0),
                       resetTimeUs);
      localizer->Optimize();
      lastPriorTime = resetTimeUs;
      tooNewCameraObservations.clear();
      return false;
    }
  }
};
