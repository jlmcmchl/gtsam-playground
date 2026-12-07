package frc.robot;

import static frc.robot.Constants.Vision.*;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.util.Units;
import java.util.stream.IntStream;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;

/** Simulated cameras. Hands raw results to gtsam and pose estimates to the WPILib estimator. */
public class Vision {
    public static class Cam {
        public final String name;
        public final Transform3d robotToCam;
        public final PhotonCamera camera;
        final PhotonPoseEstimator estimator;

        Cam(String name, Transform3d robotToCam) {
            this.name = name;
            this.robotToCam = robotToCam;
            this.camera = new PhotonCamera(name);
            this.estimator = new PhotonPoseEstimator(kTagLayout, robotToCam);
        }
    }

    /** One camera frame. */
    public record Frame(Cam cam, PhotonPipelineResult result) {}

    @FunctionalInterface
    public interface EstimateConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    // From the photonlib poseest example: trust multi-tag over single-tag, inflate with distance,
    // drop single tags beyond 4 m.
    static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);

    static Matrix<N3, N1> stdDevs(Pose2d est, PhotonPipelineResult result) {
        int numTags = 0;
        double avgDist = 0;
        for (var tgt : result.getTargets()) {
            var tagPose = kTagLayout.getTagPose(tgt.getFiducialId());
            if (tagPose.isEmpty()) continue;
            numTags++;
            avgDist += tagPose.get().toPose2d().getTranslation().getDistance(est.getTranslation());
        }
        if (numTags == 0) return kSingleTagStdDevs;
        avgDist /= numTags;
        if (numTags == 1 && avgDist > 4) {
            return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        }
        return (numTags > 1 ? kMultiTagStdDevs : kSingleTagStdDevs).times(1 + avgDist * avgDist / 30);
    }

    public final List<Cam> cams = new ArrayList<>();
    private final VisionSystemSim visionSim = new VisionSystemSim("main");

    /**
     * SIM_VISION=limited: front camera only, 20 ft range, and only the hub tags are visible. The
     * estimators still get the full field layout, like a real robot would.
     */
    public static final boolean kLimited = "limited".equals(System.getenv("SIM_VISION"));
    public static final double kLimitedRangeM = Units.feetToMeters(20);
    public static final List<Integer> kHubTags =
            IntStream.concat(IntStream.rangeClosed(2, 11), IntStream.rangeClosed(18, 27)).boxed().toList();

    /** One line for the log, read back by build_report.py. */
    public String describe() {
        var tags = kLimited ? kHubTags : kTagLayout.getTags().stream().map(FieldTag::getID).toList();
        return String.format(
                "vision={\"mode\":\"%s\",\"cameras\":[%s],\"rangeM\":%s,\"tags\":%s}",
                kLimited ? "limited" : "full",
                String.join(",", cams.stream().map(c -> "\"" + c.name + "\"").toList()),
                kLimited ? String.valueOf(kLimitedRangeM) : "null",
                tags);
    }

    public Vision(SimNoise noise) {
        visionSim.addAprilTags(
                kLimited
                        ? new Field(
                                "hub tags only",
                                "",
                                "",
                                null,
                                kTagLayout.getFieldLength(),
                                kTagLayout.getFieldWidth(),
                                "",
                                kTagLayout.getTags().stream()
                                        .filter(t -> kHubTags.contains(t.getID()))
                                        .toList())
                        : kTagLayout);
        for (var c : kLimited ? kCameras.subList(0, 1) : kCameras) {
            var cam = new Cam(c.name(), c.robotToCam());
            // Frames are rendered from where the camera really is (configured mount plus SimNoise
            // camera error); the estimators keep the configured mount
            int i = cams.size();
            var trueRobotToCam = c.robotToCam().plus(noise.camError[i]);
            cams.add(cam);
            var prop = new SimCameraProperties();
            prop.setCalibration(kResWidth, kResHeight, kIntrinsics, kDistortion);
            if (k3538) {
                // 3538's sim props; FPS from SIM_FPS. The 20 ms robot loop caps it at 50, and
                // photonlib blocks the next frame until this one's latency has passed, so 35 ms
                // latency caps it at ~28.6. SIM_LATENCY_MS (default 35) lowers that cap.
                prop.setCalibError(0.25, 0.08);
                prop.setFPS(Double.parseDouble(System.getenv().getOrDefault("SIM_FPS", "50")));
                prop.setAvgLatencyMs(Double.parseDouble(System.getenv().getOrDefault("SIM_LATENCY_MS", "35")));
                prop.setLatencyStdDevMs(5);
            } else {
                prop.setCalibError(0.35, 0.10);
                prop.setFPS(15);
                prop.setAvgLatencyMs(50);
                prop.setLatencyStdDevMs(15);
            }
            // photonlib draws pixel noise and latency from an unseeded Random otherwise
            prop.setRandomSeed(noise.cameraSeed(i));
            var sim = new PhotonCameraSim(cam.camera, prop);
            sim.enableRawStream(false);
            sim.enableProcessedStream(false);
            sim.enableDrawWireframe(false);
            if (kLimited) sim.setMaxSightRange(kLimitedRangeM);
            visionSim.addCamera(sim, trueRobotToCam);
        }
    }

    /** New frames from all cameras; also feeds single/multi-tag estimates to {@code est}. */
    public List<Frame> poll(EstimateConsumer est) {
        var frames = new ArrayList<Frame>();
        for (var cam : cams) {
            for (var result : cam.camera.getAllUnreadResults()) {
                frames.add(new Frame(cam, result));
                var e = cam.estimator.estimateCoprocMultiTagPose(result);
                if (e.isEmpty()) e = cam.estimator.estimateLowestAmbiguityPose(result);
                e.ifPresent(
                        p -> {
                            var pose = p.estimatedPose.toPose2d();
                            est.accept(pose, p.timestampSeconds, stdDevs(pose, result));
                        });
            }
        }
        return frames;
    }

    /**
     * Needs photonlib with the frame-timing fix (jlmcmchl/photonvision fix/sim-frame-timing): before
     * it, frames showed the robot 0-20 ms before their timestamps.
     */
    public void simulationPeriodic(Pose2d truePose) {
        visionSim.update(truePose);
    }

    public void resetSimPose(Pose2d pose) {
        visionSim.resetRobotPose(pose);
    }

    public static Matrix<N3, N3> intrinsics() {
        return kIntrinsics;
    }

    public static Matrix<N8, N1> distortion() {
        return kDistortion;
    }
}
