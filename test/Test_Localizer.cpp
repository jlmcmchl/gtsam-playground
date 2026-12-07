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

#include <format>

#include <gtest/gtest.h>

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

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
                              measurementNoise};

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
         measurementNoise};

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
    return CameraVisionObservation{t,           10,          corners,
                                   Cal3_S2_(K), bodyPcamera, pixelNoise};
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
  // one pass, as the node runs per input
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
    ASSERT_TRUE(localizer.AddTagObservation(
        {t - 50'000, 10, corners, Cal3_S2_(K), bodyPcamera, pixelNoise}));
    localizer.Optimize();
  }
  for (int i = 0; i < 10; i++)
    localizer.Optimize();

  const Pose3 est = localizer.GetLatestWorldToBody();
  EXPECT_LT((est.translation() - truth.translation()).norm(), 0.01);
  EXPECT_LT(Rot3::Logmap(est.rotation().between(truth.rotation())).norm(),
            0.01);
}

namespace {
// Records every factor and initial guess fed to the smoother, so a test can
// batch-solve the same problem without a window or incremental updates.
class RecordingLocalizer : public Localizer {
public:
  void Optimize() {
    all.push_back(graph.begin(), graph.end());
    init.insert(currentEstimate);
    Localizer::Optimize();
  }

  // The exact optimum of everything seen so far, at the latest state
  Pose3 BatchOptimum(const Pose3 &truth) const {
    Values start;
    for (const gtsam::Key key : init.keys())
      start.insert(key, truth);
    LevenbergMarquardtParams params;
    params.maxIterations = 200;
    params.relativeErrorTol = 1e-12;
    params.absoluteErrorTol = 1e-12;
    return LevenbergMarquardtOptimizer(all, start, params)
        .optimize()
        .at<Pose3>(GetCurrStateIdx());
  }

  NonlinearFactorGraph all;
  Values init;
};

// A stationary robot 1.7 m from tag 10 on the 2025 red reef (faces -x), with
// the robot's usual unit-sigma prior and the shipped configs' 10 px pixel
// noise. Vision is perfect: corners are projected from the true pose.
// Each odometry step runs one Optimize(), like one node pass per input.
struct StationaryTagScenario {
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  const Cal3_S2 K{1000, 1000, 0, 960 / 2, 720 / 2};
  const Pose3 truth{Rot3(), Point3{10, 4.0, 0}};
  double pixelSigma = 10.0;
  // 50 Hz odometry with a frame every 5th step (10 Hz), captured at the step
  uint64_t odomPeriodUs = 20'000;
  int visionEvery = 5;
  uint64_t latencyUs = 0;

  RecordingLocalizer localizer;
  uint64_t t = 1;

  // Reset to truth offset by (dx, dy) m and dyaw rad
  void Reset(double dx, double dy, double dyaw) {
    const Pose3 start(Rot3::Yaw(dyaw) * truth.rotation(),
                      truth.translation() + Point3(dx, dy, 0));
    localizer.Reset(start, noiseModel::Isotropic::Sigma(6, 1.0), t);
    localizer.Optimize();
  }

  void Run(double seconds) {
    Vector6 odomSigma;
    odomSigma << Vector3::Constant(0.0087), Vector3::Constant(0.004);
    const auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);
    const auto pixelNoise = noiseModel::Isotropic::Sigma(2, pixelSigma);

    PinholeCamera<Cal3_S2> camera(truth.compose(bodyPcamera), K);
    const auto worldPcorners = TagModel::WorldToCorners(10).value();
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners)
      corners.push_back(camera.project(c));

    const int steps = static_cast<int>(seconds * 1e6 / odomPeriodUs);
    for (int i = 0; i < steps; i++) {
      t += odomPeriodUs;
      localizer.AddOdometry({t, Pose3(), odomNoise});
      if (i % visionEvery == visionEvery - 1)
        EXPECT_TRUE(localizer.AddTagObservation({t - latencyUs, 10, corners,
                                                 Cal3_S2_(K), bodyPcamera,
                                                 pixelNoise}));
      localizer.Optimize();
    }
  }

  Pose3 Estimate() const { return localizer.GetLatestWorldToBody(); }
};

double TransError(const Pose3 &a, const Pose3 &b) {
  return (a.translation() - b.translation()).norm();
}
double RotError(const Pose3 &a, const Pose3 &b) {
  return Rot3::Logmap(a.rotation().between(b.rotation())).norm();
}
} // namespace

// Cauchy weights are set when a corner factor is linearized. Frames that
// arrive while the estimate is metres off get almost no weight, and with
// iSAM2's default relinearization (threshold 0.1, every 10th update) they
// were rarely reweighted: these starts locked in 1.5-3.6 m and up to pi rad
// off. The bound isn't ~0 because the optimum itself isn't (see
// LargeOffsetReachesBatchOptimum).
TEST(LocalizerTest, ConvergesFromBadInitialGuess) {
  struct Case {
    double dx, dy, dyaw;
    bool tenHz; // 10 Hz odometry, frames captured 50 ms before each step
  };
  for (const Case c : {Case{0, 1.5, 0.2, true}, Case{0, -1.5, -0.2, true},
                       Case{1, 1.5, 0.2, false}, Case{1, -1.5, -0.2, false}}) {
    SCOPED_TRACE(std::format("offset ({}, {}) m, {} rad, {} Hz", c.dx, c.dy,
                             c.dyaw, c.tenHz ? 10 : 50));
    StationaryTagScenario s;
    if (c.tenHz) {
      s.odomPeriodUs = 100'000;
      s.visionEvery = 1;
      s.latencyUs = 50'000;
    }
    s.Reset(c.dx, c.dy, c.dyaw);
    s.Run(10);
    EXPECT_LT(TransError(s.Estimate(), s.truth), 0.15);
    EXPECT_LT(RotError(s.Estimate(), s.truth), 0.07);
  }
}

// A start 1.5 m off ends 9-10 cm off after 10 s of perfect vision, and most
// of that is the right answer for this data: the batch optimum is itself
// 8-9 cm off. The prior is 1.5 sigma wrong, and one tag at 10 px barely sees
// a sideways shift paired with the yaw that keeps the tag centred. The
// smoother stops ~3 cm short of the optimum because states within
// kRelinearizeThreshold of their linearization point are not relinearized
// before they are marginalized; a threshold of 0.01 closes that gap but
// breaks RejectsPersistentWrongTag.
TEST(LocalizerTest, LargeOffsetNearBatchOptimum) {
  for (const double dyaw : {0.0, 0.2}) {
    SCOPED_TRACE(std::format("yaw offset {} rad", dyaw));
    StationaryTagScenario s;
    s.Reset(0, 1.5, dyaw);
    s.Run(10);
    const Pose3 optimum = s.localizer.BatchOptimum(s.truth);
    EXPECT_GT(TransError(optimum, s.truth), 0.05);
    EXPECT_LT(TransError(s.Estimate(), optimum), 0.04);
    EXPECT_LT(RotError(s.Estimate(), optimum), 0.02);
  }

  // With 1 px corners vision outweighs the prior and both land on truth
  StationaryTagScenario s;
  s.pixelSigma = 1.0;
  s.Reset(0, 1.5, 0.2);
  s.Run(10);
  EXPECT_LT(TransError(s.Estimate(), s.truth), 0.001);
}

// The node optimizes once per input wake (#18), so when input stops the last
// pass's estimate is what stays published. Right after a Reset, when the
// steps are large, it should already be converged: more passes over the same
// factors must not move it. Before, a first frame left it 36 cm short.
TEST(LocalizerTest, RefinesAfterInputStops) {
  for (const int frames : {1, 2, 3}) {
    SCOPED_TRACE(std::format("{} frames", frames));
    StationaryTagScenario s;
    s.Reset(0, 1.0, 0.3);
    s.Run(frames * 0.1);
    const Pose3 published = s.Estimate();
    for (int i = 0; i < 30; i++)
      s.localizer.Optimize();
    EXPECT_LT(TransError(published, s.Estimate()), 0.01);
    EXPECT_LT(RotError(published, s.Estimate()), 0.005);
  }
}

// One frame in three reports neighbouring tag 9's corners as tag 10, 4 m out
// at the shipped 10 px. Each wrong frame is weighted against an estimate that
// is still right, so it gets almost no weight; relinearizing on every 1 cm of
// movement (threshold 0.01) reweights them back in and ends 2.3 m off.
TEST(LocalizerTest, RejectsPersistentWrongTag) {
  const Pose3 bodyPcamera{Rot3(0, 0, 1, -1, 0, 0, 0, -1, 0),
                          Point3{0.5, 0, 0.5}};
  const Cal3_S2 K(1000, 1000, 0, 960 / 2, 720 / 2);
  const auto pixelNoise = noiseModel::Isotropic::Sigma(2, 10.0);
  Vector6 odomSigma;
  odomSigma << Vector3::Constant(0.0087), Vector3::Constant(0.004);
  const auto odomNoise = noiseModel::Diagonal::Sigmas(odomSigma);

  const Pose3 truth{Rot3(), Point3{7.7, 4.0, 0}};
  PinholeCamera<Cal3_S2> camera(truth.compose(bodyPcamera), K);
  auto project = [&](int tag) {
    const auto worldPcorners = TagModel::WorldToCorners(tag).value();
    std::vector<Point2> corners;
    for (const Point3 &c : worldPcorners)
      corners.push_back(camera.project(c));
    return corners;
  };

  Localizer localizer;
  localizer.Reset(truth, noiseModel::Isotropic::Sigma(6, 1.0), 1);
  localizer.Optimize();
  int frame = 0;
  for (uint64_t t = 20'000; t <= 6'000'000; t += 20'000) {
    localizer.AddOdometry({t, Pose3(), odomNoise});
    if (t % 100'000 == 0) {
      frame++;
      ASSERT_TRUE(
          localizer.AddTagObservation({t, 10, project(frame % 3 == 0 ? 9 : 10),
                                       Cal3_S2_(K), bodyPcamera, pixelNoise}));
    }
    localizer.Optimize();
  }

  const Pose3 est = localizer.GetLatestWorldToBody();
  EXPECT_LT(TransError(est, truth), 0.1);
  EXPECT_LT(RotError(est, truth), 0.1);
}
