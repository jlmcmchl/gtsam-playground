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

#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <print>
#include <string>
#include <tuple>

#include "TagModel.h"
#include "localizer.h"

using namespace gtsam;

TEST(LocalizerTest, LatencyCompensate) {
  /*
  We want:
  x in [0,-1,0]
  y in [0,0,-1]
  z in [1,0,0]
  */
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};

  // Cal3_S2 K(90, 960, 720);
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);

  // setup noise using fake numbers
  // Pixel noise, in u,v coordinates
  auto measurementNoise = noiseModel::Isotropic::Sigma(2, 2.0);

  // Noise on the prior factor we use to anchor the first pose.
  // TODO: If we initialize with enough measurements, we might be able to
  // delete this prior?
  Vector6 sigmas;
  sigmas << Vector3::Constant(0.1), Vector3::Constant(0.3);
  auto posePriorNoise = noiseModel::Diagonal::Sigmas(sigmas);

  // odometry noise
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.001), Vector3::Constant(0.05);
  auto odometryNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  Cal3_S2_ cal(K);

  auto localizer = Localizer();

  localizer.Reset(Pose3(), posePriorNoise, 5 * 1000);
  localizer.AddOdometry(OdometryObservation{
      100 * 1000, Pose3{Rot3{}, Point3{1, 0, 0}}, odometryNoise});
  localizer.AddOdometry(OdometryObservation{
      200 * 1000, Pose3{Rot3{}, Point3{1, 0, 0}}, odometryNoise});
  localizer.AddOdometry(OdometryObservation{
      300 * 1000, Pose3{Rot3{}, Point3{1, 0, 0}}, odometryNoise});
  localizer.AddOdometry(OdometryObservation{
      400 * 1000, Pose3{Rot3{}, Point3{1, 0, 0}}, odometryNoise});
  localizer.Optimize();
  auto pose = localizer.GetLatestWorldToBody();
  pose.print("Pose: ");

  CameraVisionObservation obs{240000,
                              8,
                              {
                                  {414, 166},
                                  {457, 165},
                                  {457, 122},
                                  {412, 122},
                              },
                              cal,
                              Pose3(),
                              measurementNoise,
                              "front"};

  // add vision to within isam's history
  localizer.AddTagObservation(obs);

  localizer.Optimize();
  pose = localizer.GetLatestWorldToBody();
  localizer.Print();

  // add but don't optimize
  localizer.AddOdometry(OdometryObservation{
      500 * 1000, Pose3{Rot3{}, Point3{1, 0, 0}}, odometryNoise});

  obs = {460000,
         8,
         {
             {414, 166},
             {457, 165},
             {457, 122},
             {412, 122},
         },
         cal,
         Pose3(),
         measurementNoise,
         "front"};

  localizer.AddTagObservation(obs);
  localizer.Optimize();
  pose = localizer.GetLatestWorldToBody();
  localizer.Print();
}

// Vision frames land between odometry states. Pixels are generated exactly
// from the true pose at the frame time, so a localizer that interpolates
// between odometry states sees zero residual and stays on truth, while one
// that snaps the frame to the nearest state gets biased by centimeters.
// The robot drives an arc (constant body twist), so the true pose at any time
// is start * Expmap(xi * t) and interpolating along an odometry step is exact.
// The prior is deliberately off, so the estimate only lands on truth if vision
// factors are attached at the right pose: snapping, dropping vision, or
// composing the offset in the wrong frame all leave errors of cm.
TEST(LocalizerTest, InterpolatesVisionBetweenOdometry) {
  using symbol_shorthand::X;

  // camera looks along body +x (see LatencyCompensate)
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  auto pixelNoise = noiseModel::Isotropic::Sigma(2, 1.0);

  Vector6 priorSigma;
  priorSigma << Vector3::Constant(1.0), Vector3::Constant(3.0);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.01), Vector3::Constant(0.05);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  // 4 m/s forward while yawing at 0.5 rad/s, toward tag 10 on the 2025 red
  // reef (faces -x)
  const Pose3 start{Rot3(), Point3{7, 3.9, 0}};
  Vector6 xi; // per us: [wx wy wz vx vy vz]
  xi << 0, 0, 0.5 / 1e6, 4.0 / 1e6, 0, 0;
  auto truth = [&](uint64_t t) {
    return start.compose(Pose3::Expmap(xi * static_cast<double>(t)));
  };
  const Pose3 step = Pose3::Expmap(xi * 100'000.0);

  auto observe = [&](uint64_t t) {
    PinholeCamera<Cal3_S2> camera(truth(t).compose(bodyPcamera), K);
    const auto worldPcorners = TagModel::WorldToCorners(10).value();
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners) {
      // throws CheiralityException if the tag is behind the camera
      corners.push_back(camera.project(c));
    }
    return CameraVisionObservation{
        t, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise, "front"};
  };

  // 1.4 cm off from where the robot really starts. Kept small: from larger
  // offsets (esp. rotation) iSAM2 with default relinearization settles
  // mm-to-cm short of the optimum, which is a separate localizer issue.
  const Pose3 wrongStart = start.compose(Pose3{Rot3(), Point3{0.01, -0.01, 0}});

  Localizer localizer;
  localizer.Reset(wrongStart, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  for (uint64_t t = 100'000; t <= 400'000; t += 100'000)
    localizer.AddOdometry({t, step, odomNoise});
  localizer.Optimize();

  // bracketed by two states already in the smoother
  ASSERT_TRUE(localizer.AddTagObservation(observe(140'000)));
  localizer.AddOdometry({500'000, step, odomNoise});
  // between the newest smoother state and a pending one
  ASSERT_TRUE(localizer.AddTagObservation(observe(440'000)));
  localizer.AddOdometry({600'000, step, odomNoise});
  // a repeated timestamp is ignored: it must not tie the state to itself or
  // replace the step the next frame interpolates along
  localizer.AddOdometry({600'000, step, odomNoise});
  // bracketed by two pending states
  ASSERT_TRUE(localizer.AddTagObservation(observe(540'000)));
  // exact hit on a state
  ASSERT_TRUE(localizer.AddTagObservation(observe(300'000)));
  // iSAM2 takes one Gauss-Newton step per update; let it converge from the
  // initial guess like the node's loop would
  for (int i = 0; i < 10; i++)
    localizer.Optimize();

  const auto history = localizer.GetPoseHistory();
  ASSERT_EQ(history.size(), 7u);
  for (size_t i = 0; i < history.size(); i++) {
    const Pose3 est = Pose3dToGtsamPose3(history[i]);
    const Pose3 expected = truth(i * 100'000);
    EXPECT_LT((est.translation() - expected.translation()).norm(), 1e-3)
        << "state " << i;
    EXPECT_LT(Rot3::Logmap(est.rotation().between(expected.rotation())).norm(),
              1e-3)
        << "state " << i;
  }
}

// A stationary robot sees tag 10 in each of 20 frames. Three frames are wrong:
// one reports neighbouring tag 9's corners as tag 10 (a decode error) and two
// have one corner dragged 50 px (glare). With plain Gaussian pixel noise the
// estimate ends 70 cm off (1.8 m at worst) and a Huber kernel 3 cm; with the
// Cauchy kernel it stays within 1 cm.
TEST(LocalizerTest, RejectsOutlierTagObservations) {
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  auto pixelNoise = noiseModel::Isotropic::Sigma(2, 1.0);

  Vector6 priorSigma;
  priorSigma << Vector3::Constant(1.0), Vector3::Constant(3.0);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.0087), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  // 1.7 m from tag 10 on the 2025 red reef (faces -x); tag 9 is also in view
  const Pose3 truth{Rot3(), Point3{10, 4.0, 0}};
  PinholeCamera<Cal3_S2> camera(truth.compose(bodyPcamera), K);
  auto project = [&](int tag) {
    const auto worldPcorners = TagModel::WorldToCorners(tag).value();
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners)
      corners.push_back(camera.project(c));
    return corners;
  };

  Localizer localizer;
  localizer.Reset(truth, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  localizer.AddOdometry({100'000, Pose3(), odomNoise});
  localizer.Optimize();
  for (uint64_t t = 200'000; t <= 2'100'000; t += 100'000) {
    localizer.AddOdometry({t, Pose3(), odomNoise});
    std::vector<Point2> corners = project(t == 800'000 ? 9 : 10);
    if (t == 500'000)
      corners[0] += Point2(40, -30);
    if (t == 1'400'000)
      corners[2] += Point2(-30, 40);
    ASSERT_TRUE(
        localizer.AddTagObservation({t - 50'000, 10, corners, Cal3_S2_(K),
                                     bodyPcamera, pixelNoise, "front"}));
    localizer.Optimize();
  }
  for (int i = 0; i < 10; i++)
    localizer.Optimize();

  const Pose3 est = localizer.GetLatestWorldToBody();
  EXPECT_LT((est.translation() - truth.translation()).norm(), 0.01);
  EXPECT_LT(Rot3::Logmap(est.rotation().between(truth.rotation())).norm(),
            0.01);
}

// Each camera's mount is a chain of smoother variables (C keys). The current
// key must stay in the lag window through a stretch without frames longer than
// the lag, and a changed robotTcam must start over from the new value rather
// than stay tied to the old one. Stationary robot, one camera, 10 Hz: frames
// from the configured mount A until 2 s, none until 8 s (lag is 5 s), A
// again until 9 s, then from mount B, 5 cm to the side, with robotTcam
// updated to match. Mount variables pinned to A would leave the pose cm off.
TEST(LocalizerTest, CameraMountSurvivesGapsAndReanchors) {
  const Pose3 mountA{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.5, 0, 0.5}};
  const Pose3 mountB{mountA.rotation(), Point3{0.5, 0.05, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  auto pixelNoise = noiseModel::Isotropic::Sigma(2, 1.0);
  Vector6 priorSigma;
  priorSigma << Vector3::Constant(1.0), Vector3::Constant(3.0);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.0087), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  const Pose3 truth{Rot3(), Point3{10, 4.0, 0}};
  auto observe = [&](uint64_t t, const Pose3 &mount) {
    PinholeCamera<Cal3_S2> camera(truth.compose(mount), K);
    // Copy first: ranging over .value() of the temporary optional dangles
    const auto worldPcorners = TagModel::WorldToCorners(10).value();
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners)
      corners.push_back(camera.project(c));
    return CameraVisionObservation{t,     10,         corners, Cal3_S2_(K),
                                   mount, pixelNoise, "front"};
  };

  struct Probe : Localizer {
    // The camera's current mount key, if it is still in the smoother
    std::optional<Pose3> Mount(const std::string &camera) const {
      const auto mount = cameraMounts.find(camera);
      if (mount == cameraMounts.end() ||
          !smootherISAM2.timestamps().contains(mount->second.key))
        return std::nullopt;
      return smootherISAM2.calculateEstimate<Pose3>(mount->second.key);
    }
  };
  Probe localizer;
  localizer.Reset(truth, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  localizer.AddOdometry({100'000, Pose3(), odomNoise});
  localizer.Optimize();
  for (uint64_t t = 200'000; t <= 12'000'000; t += 100'000) {
    localizer.AddOdometry({t, Pose3(), odomNoise});
    if (t < 2'000'000 || t >= 8'000'000)
      ASSERT_TRUE(localizer.AddTagObservation(
          observe(t - 50'000, t < 9'000'000 ? mountA : mountB)));
    localizer.Optimize();
    // through the gap, the chain's current key stays in the window
    if (t == 7'900'000)
      ASSERT_TRUE(localizer.Mount("front").has_value());
  }

  const Pose3 est = localizer.GetLatestWorldToBody();
  EXPECT_LT((est.translation() - truth.translation()).norm(), 0.005);
  const auto mount = localizer.Mount("front");
  ASSERT_TRUE(mount.has_value());
  EXPECT_LT((mount->translation() - mountB.translation()).norm(), 0.005);
}

// A robotTcam that changes every frame (a turret, or a publisher whose value
// jitters) must not start a new mount chain per frame: each one is a new
// variable with its own prior and, with two cameras, a common-shift factor.
// Stationary robot, two cameras at 25 Hz; the front one's reported (and
// true) mount swings +-0.6 deg in yaw.
TEST(LocalizerTest, ChangingRobotTcamDoesNotRestartChainEveryFrame) {
  struct Probe : Localizer {
    int MountKeys() const {
      int n = 0;
      for (const auto &[key, t] : smootherISAM2.timestamps())
        n += Symbol(key).chr() == 'C';
      return n;
    }
  };
  const Pose3 front{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.5, 0, 0.5}};
  const Pose3 back{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.3, 0.2, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.001), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);
  const Pose3 truth{Rot3(), Point3{6, 4, 0}};
  const auto worldPcorners = TagModel::WorldToCorners(10).value();

  Probe localizer;
  localizer.Reset(truth, noiseModel::Isotropic::Sigma(6, 0.1), 1);
  localizer.Optimize();
  for (uint64_t t = 20'000; t <= 8'000'000; t += 20'000) {
    localizer.AddOdometry({t, Pose3(), odomNoise});
    const bool isFront = t % 40'000 == 0;
    const Pose3 mount =
        isFront ? Pose3(Rot3::Yaw(0.01 * std::sin(t * 1e-5)), Point3()) * front
                : back;
    PinholeCamera<Cal3_S2> camera(truth.compose(mount), K);
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners)
      corners.push_back(camera.project(c));
    ASSERT_TRUE(localizer.AddTagObservation(
        {t - 10'000, 10, corners, Cal3_S2_(K), mount,
         noiseModel::Isotropic::Sigma(2, 1.0), isFront ? "front" : "back"}));
    localizer.Optimize();
  }

  // A chain steps once a second: ~6 keys per camera in the 5.5 s window
  EXPECT_LE(localizer.MountKeys(), 20);
  const Pose3 est = localizer.GetLatestWorldToBody();
  EXPECT_LT((est.translation() - truth.translation()).norm(), 0.005);
}

// Odometry that reports a climb (1 cm and 0.5 deg of pitch per step, e.g. a
// tilted gyro) with no vision. Without the planar prior z ends 1 m off and
// roll/pitch 29/40 deg after 100 steps; the prior holds them to 4 cm and
// 2.3 deg while yaw still follows odometry. Config can turn it off.
static Pose3 ClimbWithoutVision(bool planarPrior) {
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.005), Vector3::Constant(0.01);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);
  const Pose3 step{Rot3::Rz(0.01) * Rot3::Ry(0.0087), Point3{0.05, 0, 0.01}};

  Localizer localizer(planarPrior);
  localizer.Reset(Pose3(), noiseModel::Isotropic::Sigma(6, 0.01), 1);
  for (uint64_t i = 1; i <= 100; i++) {
    localizer.AddOdometry({i * 20'000, step, odomNoise});
    localizer.Optimize();
  }

  const Pose3 est = Pose3dToGtsamPose3(localizer.GetPoseHistory().back());
  std::println("planarPrior {}: final z {:.3f} m roll {:.2f} pitch {:.2f} yaw "
               "{:.2f} deg",
               planarPrior, est.z(), est.rotation().roll() * 180 / M_PI,
               est.rotation().pitch() * 180 / M_PI,
               est.rotation().yaw() * 180 / M_PI);
  return est;
}

TEST(LocalizerTest, PlanarPriorHoldsZRollPitch) {
  const Pose3 est = ClimbWithoutVision(true);
  EXPECT_LT(std::abs(est.z()), 0.1);
  EXPECT_LT(std::abs(est.rotation().roll()), 0.05);
  EXPECT_LT(std::abs(est.rotation().pitch()), 0.05);
  // yaw is free: 100 x 0.01 rad
  EXPECT_NEAR(est.rotation().yaw(), 1.0, 0.02);
}

TEST(LocalizerTest, PlanarPriorOffFollowsOdometry) {
  const Pose3 est = ClimbWithoutVision(false);
  // z, roll and pitch follow odometry: z 1 m off, roll/pitch 29/40 deg
  EXPECT_GT(std::abs(est.z()), 0.5);
  EXPECT_GT(std::abs(est.rotation().roll()), 0.3);
  EXPECT_GT(std::abs(est.rotation().pitch()), 0.3);
}

// The anchor state from Reset() gets the planar prior too: a pose prior that
// is loose (the robot's and the recovery path's are 1 rad / 1 m) and tilted
// reads flat after one optimize, not only once odometry arrives.
TEST(LocalizerTest, PlanarPriorCoversResetAnchor) {
  const Pose3 tilted{Rot3::Ry(0.3), Point3{2, 3, 0.5}};
  for (const bool planarPrior : {true, false}) {
    Localizer localizer(planarPrior);
    localizer.Reset(tilted, noiseModel::Isotropic::Sigma(6, 1.0), 1);
    localizer.Optimize();
    const Pose3 est = localizer.GetLatestWorldToBody();
    if (planarPrior) {
      EXPECT_LT(std::abs(est.z()), 0.01);
      EXPECT_LT(std::abs(est.rotation().pitch()), 0.01);
    } else {
      EXPECT_NEAR(est.z(), 0.5, 1e-6);
      EXPECT_NEAR(est.rotation().pitch(), 0.3, 1e-6);
    }
    // x/y are left alone
    EXPECT_NEAR(est.x(), 2, 1e-3);
    EXPECT_NEAR(est.y(), 3, 1e-3);
  }
}

// Odometry older than the latest state (out of order, or repeated) is
// dropped: it would add a second step into an existing state, and a second
// planar prior on it, and move the "latest" state back in time.
TEST(LocalizerTest, DropsOdometryOlderThanLatestState) {
  auto odomNoise = noiseModel::Isotropic::Sigma(6, 0.01);
  const Pose3 step{Rot3(), Point3{1, 0, 0}};
  Localizer localizer;
  localizer.Reset(Pose3(), noiseModel::Isotropic::Sigma(6, 0.01), 1);
  localizer.AddOdometry({100'000, step, odomNoise});
  localizer.AddOdometry({200'000, step, odomNoise});
  localizer.AddOdometry({100'000, Pose3{Rot3(), Point3{5, 0, 0}}, odomNoise});
  localizer.AddOdometry({150'000, step, odomNoise});
  localizer.Optimize();

  EXPECT_EQ(localizer.GetLastOdomTime(), 200'000u);
  EXPECT_EQ(Symbol(localizer.GetCurrStateIdx()).index(), 200'000u);
  EXPECT_NEAR(localizer.GetLatestWorldToBody().x(), 2.0, 1e-3);
}

// Worn wheels: odometry reports 1/0.95 of the real travel. Driving at tag 10
// with a frame every 100 ms, the localizer should learn the 0.95 scale and
// stay on truth instead of being dragged 5% ahead between frames.
TEST(LocalizerTest, LearnsOdometryScale) {
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  auto pixelNoise = noiseModel::Isotropic::Sigma(2, 1.0);

  Vector6 priorSigma;
  priorSigma << Vector3::Constant(0.1), Vector3::Constant(0.1);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.001), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  // 1 m/s forward toward tag 10 (2025 red reef, faces -x)
  const Pose3 start{Rot3(), Point3{6, 4.0, 0}};
  auto truth = [&](uint64_t t) {
    return start.compose(Pose3{Rot3(), Point3{t * 1e-6, 0, 0}});
  };
  const Pose3 reportedStep{Rot3(), Point3{0.02 / 0.95, 0, 0}};

  Localizer localizer;
  localizer.Reset(start, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  for (uint64_t t = 20'000; t <= 3'000'000; t += 20'000) {
    localizer.AddOdometry({t, reportedStep, odomNoise});
    if (t % 100'000 == 0) {
      PinholeCamera<Cal3_S2> camera(truth(t - 10'000).compose(bodyPcamera), K);
      std::vector<Point2> corners;
      // copy: .value() on the temporary optional dangles in a range-for before
      // C++23 (gcc 14 frees it before the loop body runs)
      const auto worldPcorners = TagModel::WorldToCorners(10).value();
      for (const Point3 &c : worldPcorners)
        corners.push_back(camera.project(c));
      ASSERT_TRUE(localizer.AddTagObservation(
          {t - 10'000, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise}));
    }
    localizer.Optimize();
  }

  EXPECT_NEAR(localizer.GetLatestOdomScale(), 0.95, 0.005);
  EXPECT_LT((localizer.GetLatestWorldToBody().translation() -
             truth(3'000'000).translation())
                .norm(),
            0.005);

  // Wheel wear survives a pose reset: re-anchor on truth, then drive 0.5 s
  // blind. With the scale back at 1 the pose would run ~2.6 cm ahead.
  localizer.Reset(truth(3'000'000), noiseModel::Diagonal::Sigmas(priorSigma),
                  3'000'001);
  for (uint64_t t = 3'020'000; t <= 3'500'000; t += 20'000) {
    localizer.AddOdometry({t, reportedStep, odomNoise});
    localizer.Optimize();
  }
  EXPECT_NEAR(localizer.GetLatestOdomScale(), 0.95, 0.005);
  EXPECT_LT((localizer.GetLatestWorldToBody().translation() -
             truth(3'500'000).translation())
                .norm(),
            0.005);
}

// A reset after a diverged solve must not carry a nonsense scale over.
TEST(LocalizerTest, ResetDropsImplausibleScale) {
  struct Probe : Localizer {
    void SetScale(double s) { scale_latest = s; }
  };
  Probe localizer;
  for (double bad : {0.2, 5.0, std::nan("")}) {
    localizer.SetScale(bad);
    localizer.Reset(Pose3(), noiseModel::Isotropic::Sigma(6, 0.1), 1);
    EXPECT_EQ(localizer.GetLatestOdomScale(), 1.0) << bad;
  }
}

// The scale key joins ~50 states. Once the smoother starts marginalizing, an
// update must still only re-eliminate the top of the Bayes tree, not the
// whole 5 s window (that made #19's loop ~7x slower). Frames arrive 70 ms
// late, as on a robot: they hit states a few steps back, which is what let
// COLAMD put an old state above newer ones (big re-eliminations when it
// expired) with newestKeysLast.
TEST(LocalizerTest, ScaleKeepsUpdatesIncremental) {
  struct Probe : Localizer {
    size_t Reeliminated() const {
      return smootherISAM2.getISAM2Result().variablesReeliminated;
    }
  };
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.001), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);
  // back and forth in front of tag 10
  auto truth = [](uint64_t t) {
    return Pose3(Rot3(), Point3{6 + std::sin(0.5 * t * 1e-6), 4, 0});
  };
  const auto worldPcorners = TagModel::WorldToCorners(10).value();
  constexpr uint64_t kLatencyUs = 70'000;

  Probe localizer;
  localizer.Reset(truth(0), noiseModel::Isotropic::Sigma(6, 0.1), 1);
  size_t worst = 0;
  for (uint64_t t = 20'000; t <= 12'000'000; t += 20'000) {
    localizer.AddOdometry({t, truth(t - 20'000).between(truth(t)), odomNoise});
    // a frame every 60 ms, taken kLatencyUs before it arrives
    if (t % 60'000 == 0 && t > kLatencyUs) {
      const uint64_t shot = t - kLatencyUs;
      PinholeCamera<Cal3_S2> camera(truth(shot).compose(bodyPcamera), K);
      std::vector<Point2> corners;
      for (const Point3 &c : worldPcorners)
        corners.push_back(camera.project(c));
      localizer.AddTagObservation({shot, 10, corners, Cal3_S2_(K), bodyPcamera,
                                   noiseModel::Isotropic::Sigma(2, 1.0)});
    }
    localizer.Optimize();
    // past the 5 s lag the window holds ~255 variables
    if (t > 6'000'000)
      worst = std::max(worst, localizer.Reeliminated());
  }
  EXPECT_LT(worst, 20u);
}

// A detection can only come from a tag in front of the camera. If the tag's
// predicted position is behind it, the ID or robotTcam is wrong (or the
// estimate is far off): the projection mirrors through the camera center and
// would drag the pose toward a nonsense fit, so the frame is rejected.
TEST(LocalizerTest, RejectsTagBehindCamera) {
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  auto pixelNoise = noiseModel::Isotropic::Sigma(2, 1.0);
  Vector6 priorSigma;
  priorSigma << Vector3::Constant(1.0), Vector3::Constant(1.0);
  auto odomNoise = noiseModel::Isotropic::Sigma(6, 0.01);

  // Tag 10 faces -x; the robot sits 1.7 m in front of it facing away, so the
  // tag is behind the camera. The corners are what a camera facing the tag
  // would see, as if a tag on the other side were mis-read as 10.
  const Pose3 facingTag{Rot3(), Point3{10, 4.0, 0}};
  const Pose3 robot{Rot3::Yaw(M_PI), Point3{10, 4.0, 0}};
  PinholeCamera<Cal3_S2> camera(facingTag.compose(bodyPcamera), K);
  const auto worldPcorners = TagModel::WorldToCorners(10).value();
  std::vector<Point2> corners;
  for (const Point3 &c : worldPcorners)
    corners.push_back(camera.project(c));

  Localizer localizer;
  localizer.Reset(robot, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  localizer.AddOdometry({100'000, Pose3(), odomNoise});
  localizer.Optimize();
  localizer.AddOdometry({200'000, Pose3(), odomNoise});

  // Before the newest smoother state, and between it and a pending one
  EXPECT_FALSE(localizer.AddTagObservation(
      {50'000, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise}));
  EXPECT_FALSE(localizer.AddTagObservation(
      {150'000, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise}));
  // The same corners on a robot that faces the tag are fine
  Localizer facing;
  facing.Reset(facingTag, noiseModel::Diagonal::Sigmas(priorSigma), 1);
  facing.AddOdometry({100'000, Pose3(), odomNoise});
  facing.Optimize();
  EXPECT_TRUE(facing.AddTagObservation(
      {50'000, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise}));
}

// Mount keys tie together every state that saw their camera. Past the 5 s
// lag, most updates must still only re-eliminate the top of the Bayes tree;
// #23 re-eliminated ~100 variables on a third of them (2.5x the loop time).
TEST(LocalizerTest, MountsKeepUpdatesIncremental) {
  struct Probe : Localizer {
    size_t Reeliminated() const {
      return smootherISAM2.getISAM2Result().variablesReeliminated;
    }
  };
  const Pose3 front{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.5, 0, 0.5}};
  const Pose3 back{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0), Point3{0.3, 0.2, 0.5}};
  Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.001), Vector3::Constant(0.004);
  auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);
  // back and forth in front of tag 10
  auto truth = [](uint64_t t) {
    return Pose3(Rot3(), Point3{6 + std::sin(0.5 * t * 1e-6), 4, 0});
  };
  const auto worldPcorners = TagModel::WorldToCorners(10).value();

  Probe localizer;
  localizer.Reset(truth(0), noiseModel::Isotropic::Sigma(6, 0.1), 1);
  int updates = 0, big = 0;
  for (uint64_t t = 20'000; t <= 10'000'000; t += 20'000) {
    localizer.AddOdometry({t, truth(t - 20'000).between(truth(t)), odomNoise});
    // each camera at ~17 Hz, offset from each other
    for (const auto &[name, mount, phase] :
         {std::tuple{"front", front, 0}, std::tuple{"back", back, 20'000}}) {
      if ((t + phase) % 60'000 != 0)
        continue;
      PinholeCamera<Cal3_S2> camera(truth(t - 10'000).compose(mount), K);
      std::vector<Point2> corners;
      for (const Point3 &c : worldPcorners)
        corners.push_back(camera.project(c));
      localizer.AddTagObservation({t - 10'000, 10, corners, Cal3_S2_(K), mount,
                                   noiseModel::Isotropic::Sigma(2, 1.0), name});
    }
    localizer.Optimize();
    // past the lag the window holds ~250 variables
    if (t > 6'000'000) {
      ++updates;
      big += localizer.Reeliminated() >= 30;
    }
  }
  EXPECT_LT(big, updates / 10) << big << " of " << updates;
}
