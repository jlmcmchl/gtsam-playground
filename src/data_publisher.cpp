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

#include "data_publisher.h"

#include <wpi/nt/NetworkTableInstance.hpp>

#include "gtsam_utils.h"
#include "localizer.h"

using std::vector;
using namespace gtsam;

DataPublisher::DataPublisher(std::string rootTable,
                             std::shared_ptr<Localizer> localizer_)
    : localizer(localizer_),
      optimizedPosePub(wpi::nt::NetworkTableInstance::GetDefault()
                           .GetStructTopic<wpi::math::Pose3d>(
                               rootTable + "/output/optimized_pose")
                           .Publish({
                               .sendAll = true,
                               .keepDuplicates = true,
                           })),
      trajectoryHistoryPub(wpi::nt::NetworkTableInstance::GetDefault()
                               .GetStructArrayTopic<wpi::math::Pose3d>(
                                   rootTable + "/output/optimized_traj")
                               .Publish({
                                   .sendAll = true,
                                   .keepDuplicates = true,
                               })),
      stdDevPub(wpi::nt::NetworkTableInstance::GetDefault()
                    .GetDoubleArrayTopic(rootTable + "/output/pose_stddev")
                    .Publish({
                        .sendAll = true,
                        .keepDuplicates = true,
                    })),
      odomScalePub(wpi::nt::NetworkTableInstance::GetDefault()
                       .GetDoubleTopic(rootTable + "/output/odom_scale")
                       .Publish()),
      readyToOptimizePub(
          wpi::nt::NetworkTableInstance::GetDefault()
              .GetBooleanTopic(rootTable + "/output/ready_to_optimize")
              .Publish({
                  .sendAll = true,
                  .keepDuplicates = true,
              })),
      hadIssuePub(wpi::nt::NetworkTableInstance::GetDefault()
                      .GetBooleanTopic(rootTable + "/output/had_issue")
                      .Publish({
                          .sendAll = true,
                          .keepDuplicates = true,
                      })) {}

void DataPublisher::Update() {
  if (!localizer) {
    throw std::runtime_error("Localizer was null");
  }

  // localizer time is us; NT timestamps are ns since WPILib 2027
  // NT sends local ns as (ns - server offset) / 1000, truncated. Our µs is
  // floor(local ns / 1000) and the offset isn't µs-aligned, so plain * 1000
  // lands 1 µs before the odometry timestamp the robot sent. The last ns of the
  // µs maps back to exactly that wire µs.
  auto time = static_cast<int64_t>(localizer->GetLastOdomTime()) * 1000 + 999;

  {
    auto est = localizer->GetLatestWorldToBody();
    optimizedPosePub.Set(GtsamToFrcPose3d(est), time);
  }
  {
    auto mat = localizer->GetPoseComponentStdDevs();
    std::vector<double> vec(mat.data(), mat.data() + mat.rows() * mat.cols());
    stdDevPub.Set(vec, time);
  }
  odomScalePub.Set(localizer->GetLatestOdomScale(), time);
  {
    static int i;
    i++;

    // if (i % 3 == 2)
    //   trajectoryHistoryPub.Set(localizer->GetPoseHistory());
  }
}

void DataPublisher::UpdateStatus(bool readyToOptimize, bool hadIssue) {
  readyToOptimizePub.Set(readyToOptimize);
  hadIssuePub.Set(hadIssue);
}
