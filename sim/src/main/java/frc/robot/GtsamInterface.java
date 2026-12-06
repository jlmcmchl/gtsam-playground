package frc.robot;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.geometry.Twist3d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.RobotController;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.photonvision.targeting.PhotonPipelineResult;

/**
 * Publishes the inputs gtsam-node expects (see the node's README / listeners), plus ground truth
 * for analysis. All timestamps are NT time in nanoseconds (the NT4 wire still carries microseconds,
 * so gtsam-node sees microseconds whichever WPILib it was built with).
 */
public class GtsamInterface {
    static final String kRoot = "/gtsam_meme";

    private final NetworkTableInstance nt = NetworkTableInstance.getDefault();
    private final StructPublisher<Twist3d> odomPub =
            nt.getStructTopic(kRoot + "/input/odom_twist", Twist3d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
    private final DoublePublisher slipPub =
            nt.getDoubleTopic(kRoot + "/input/odom_slip_scale")
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
    private final StructPublisher<Pose3d> priorPub =
            nt.getStructTopic(kRoot + "/input/pose_initial_guess", Pose3d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
    private final StringPublisher layoutPub =
            nt.getStringTopic(kRoot + "/input/tag_layout").publish(PubSubOption.SEND_ALL);

    // Analysis-only topics
    private final StructPublisher<Pose2d> truthPub =
            nt.getStructTopic("/sim/truth", Pose2d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
    private final StructPublisher<Pose2d> wpilibPub =
            nt.getStructTopic("/sim/wpilib_est", Pose2d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);
    private final StructPublisher<Pose2d> deadReckonPub =
            nt.getStructTopic("/sim/odom_only", Pose2d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);

    // PhotonVision pose estimates at their capture timestamps, to check vision timing against truth
    private final StructPublisher<Pose2d> visionEstPub =
            nt.getStructTopic("/sim/vision_est", Pose2d.struct)
                    .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES);

    public void sendVisionEst(Pose2d pose, double fpgaSeconds) {
        visionEstPub.set(pose, fpgaToNt(fpgaSeconds));
    }

    private record CamPubs(
            StructArrayPublisher<TagDetection> tags,
            StructPublisher<Transform3d> robotTcam,
            DoubleArrayPublisher intrinsics) {}

    private final Map<String, CamPubs> cams = new HashMap<>();
    private final SimNoise noise;

    public GtsamInterface(SimNoise noise) {
        this.noise = noise;
    }
    private Pose2d deadReckoned = new Pose2d();

    /** Current time in the NT timebase, nanoseconds. */
    public static long now() {
        return NetworkTablesJNI.now();
    }

    /**
     * Convert a monotonic-clock timestamp (seconds, e.g. a photon capture time) to NT nanoseconds.
     */
    public static long fpgaToNt(double fpgaSeconds) {
        long offset = NetworkTablesJNI.now() - RobotController.getMonotonicTime();
        return (long) (fpgaSeconds * 1e9) + offset;
    }

    /**
     * The layout in the pre-2027 AprilTagFieldLayout JSON format, which every gtsam-node version
     * reads (2027 Field JSON puts tags under "field-tags" instead).
     */
    public void sendLayout(Field layout) {
        var sb = new StringBuilder("{\"tags\":[");
        var tags = layout.getTags();
        for (int i = 0; i < tags.size(); i++) {
            var p = tags.get(i).getPose();
            var q = p.getRotation().getQuaternion();
            if (i > 0) sb.append(',');
            sb.append(String.format(java.util.Locale.ROOT,
                    "{\"ID\":%d,\"pose\":{\"translation\":{\"x\":%s,\"y\":%s,\"z\":%s},"
                            + "\"rotation\":{\"quaternion\":{\"W\":%s,\"X\":%s,\"Y\":%s,\"Z\":%s}}}}",
                    tags.get(i).getID(), p.getX(), p.getY(), p.getZ(), q.getW(), q.getX(), q.getY(), q.getZ()));
        }
        sb.append(String.format(java.util.Locale.ROOT, "],\"field\":{\"length\":%s,\"width\":%s}}",
                layout.getFieldLength(), layout.getFieldWidth()));
        layoutPub.set(sb.toString(), now());
    }

    public void sendPrior(Pose2d pose, long timeNs) {
        priorPub.set(new Pose3d(pose), timeNs);
        deadReckoned = pose;
    }

    /**
     * Odometry motion since the previous call, sampled at {@code timeNs}, and the slip detector's
     * translation noise multiplier for it (sent first, so the node has it when the twist arrives).
     */
    public void sendOdom(Twist2d twist, double slipScale, long timeNs) {
        slipPub.set(slipScale, timeNs);
        odomPub.set(new Twist3d(twist.dx, twist.dy, 0, 0, 0, twist.dtheta), timeNs);
        deadReckoned = deadReckoned.plus(twist.exp());
        deadReckonPub.set(deadReckoned, timeNs);
    }

    public void sendTruth(Pose2d truth, Pose2d wpilibEst, long timeNs) {
        truthPub.set(truth, timeNs);
        wpilibPub.set(wpilibEst, timeNs);
    }

    /** One camera frame: raw (distorted) corners stamped with the capture time. */
    public void sendFrame(Vision.Frame f) {
        var pubs =
                cams.computeIfAbsent(
                        f.cam().name,
                        name -> {
                            String base = kRoot + "/" + name + "/input/";
                            return new CamPubs(
                                    nt.getStructArrayTopic(base + "tags", TagDetection.struct)
                                            .publish(PubSubOption.SEND_ALL, PubSubOption.KEEP_DUPLICATES),
                                    nt.getStructTopic(base + "robotTcam", Transform3d.struct).publish(),
                                    nt.getDoubleArrayTopic(base + "cam_intrinsics").publish());
                        });
        long t = fpgaToNt(f.result().getTimestampSeconds());
        pubs.intrinsics().set(intrinsics(), t);
        pubs.robotTcam().set(f.cam().robotToCam, t);
        pubs.tags().set(detections(f.result()), t);
    }

    /** [fx fy cx cy k1 k2 p1 p2 k3 k4 k5 k6], the 12-element form the node expects. */
    private static double[] intrinsics() {
        var k = Vision.intrinsics();
        var d = Vision.distortion();
        double[] out = new double[12];
        out[0] = k.get(0, 0);
        out[1] = k.get(1, 1);
        out[2] = k.get(0, 2);
        out[3] = k.get(1, 2);
        for (int i = 0; i < 8; i++) out[4 + i] = d.get(i, 0);
        return out;
    }

    private TagDetection[] detections(PhotonPipelineResult r) {
        List<TagDetection> out = new java.util.ArrayList<>();
        for (var t : r.getTargets()) {
            var c = t.getDetectedCorners();
            if (c.size() != 4) continue;
            double[] flat = new double[8];
            for (int i = 0; i < 4; i++) {
                flat[2 * i] = c.get(i).x;
                flat[2 * i + 1] = c.get(i).y;
            }
            int id = noise.corruptDetection(t.getFiducialId(), flat, Constants.Vision.kTagLayout);
            out.add(new TagDetection(id, flat));
        }
        return out.toArray(new TagDetection[0]);
    }
}
