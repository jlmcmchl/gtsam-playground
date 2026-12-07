package frc.robot;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import java.util.Arrays;
import java.util.Random;
import java.util.Set;
import java.util.stream.Collectors;

/**
 * Odometry error sources for the sim. Each one corrupts what the sensors report (or, for carpet,
 * how the robot really moves) and can be enabled independently via the SIM_NOISE env var, a comma
 * separated list of: gyro, wheel, wear, azimuth, carpet+, carpet-, quant, all, cam, outlier, slip,
 * collision, none (default none).
 *
 * <p>wear: every wheel's effective radius is SIM_WEAR_PCT (default 5) percent smaller than configured,
 * so odometry over-reports all travel by 1 / (1 - pct/100).
 *
 * <p>cam (not part of all): each camera's real mount differs from the configured robotToCam by a
 * random offset; frames are rendered from the real mount, estimators use the configured one.
 *
 * <p>outlier (not part of all): a stress test for the node's robust vision noise, not a model of a
 * real detector's error rates. Per detection sent to gtsam-node, with probability
 * kOutlierWrongIdProb the ID is off by one (a decode error naming a neighbouring tag, so the frame
 * looks plausible; far more often than a real 36h11 decoder gets one wrong), and with probability
 * kOutlierCornerProb one corner is moved kOutlierCornerMinFrac..kOutlierCornerMaxFrac of the tag's
 * mean side length in pixels in a random direction (glare or an occluding edge pulling the quad
 * fit). A move that would leave the quad non-convex or flip its winding is redrawn, since a real
 * detector never emits one. The WPILib estimator still sees the clean frames.
 *
 * <p>slip (not part of all): traction-limited tread. Whenever the wheels' field-frame acceleration
 * exceeds kSlipAccel, the excess slips: the true robot lags the wheels by kSlipSeconds x excess
 * acceleration x dt per step, along the acceleration. The encoders over-report travel when
 * launching and under-report it when braking (the robot slides on), so a launch and a matching stop
 * cancel and lasting error comes from turning, where the acceleration is sideways. Only
 * translational acceleration counts: spinning in place never slips. kSlipAccel stands in for the
 * traction limit; real carpet grips to ~10 m/s^2, but the scripted scenarios peak around 2 m/s^2.
 *
 * <p>collision (not part of all): while any wheel turns faster than kCollisionMinWheelSpeed
 * (spinning in place counts), events start as a Poisson process with mean one per
 * kCollisionMeanPeriodS, so the count per run varies by seed and can be zero. Half are pushes: over kPushDurationS the true robot is shoved
 * kPushMinM..kPushMaxM in a random direction and yawed up to kPushMaxYawDeg (the gyro sees the yaw,
 * the encoders see nothing). Half are pins: for kPinMinS..kPinMaxS the robot is held in place
 * (against a wall or another robot) while the wheels keep spinning at the commanded speed, so
 * odometry reports travel that never happened. Separate random stream.
 *
 * <p>Per-run constants are drawn once from SIM_SEED (default 1), and the per-step streams (gyro
 * random walk, outlier, collision, photonlib's pixel noise and latency) are seeded from it too.
 * Together with Robot's held and paced clock, this makes a run's sim side (truth, odometry,
 * frames, WPILib estimate) identical for the same seed; only gtsam-node's NT batching varies.
 */
public final class SimNoise {
    // Magnitudes (1 sigma for drawn values). Ballpark FRC swerve figures, not measurements.
    public static final double kGyroScaleSigma = 0.003; // fraction of rotation
    public static final double kGyroDriftSigmaDegPerMin = 0.25; // constant bias rate
    public static final double kGyroArwDegPerSqrtS = 0.01; // angle random walk
    public static final double kWheelScaleSigma = 0.015; // fraction of distance, per module
    public static final double kAzimuthOffsetSigmaDeg = 0.5; // per module
    public static final double kCarpetFraction = 0.02; // extra travel along the nap
    // Encoder resolution with quantization on: CANcoder-style steer, Falcon/Kraken drive
    public static final double kSteerRadPerCountQuant = 2 * Math.PI / 4096;
    public static final double kDriveCountsPerMotorRevQuant = 2048;
    // With quantization off: fine enough to be exact for the control run. The sim HAL keeps
    // an int32 count, so keep within range (+-2000 rad / m of travel).
    public static final double kFineResolution = 1e-6;

    public final boolean gyro, wheel, wear, azimuth, quant;
    public final double wearFraction;
    public static final double kCamTransSigmaM = 0.01; // per axis
    public static final double kCamRotSigmaDeg = 1.0; // roll, pitch, yaw
    public final boolean cam;
    /** Real mount = configured robotToCam.plus(camError[i]), i.e. the error is in the camera frame. */
    public final Transform3d[] camError = new Transform3d[4];
    /**
     * Seed for photonlib's pixel noise and latency on camera i (see Vision). Drawn from their own
     * stream, not seed + i, so cameras of neighbouring seeds don't share a stream.
     */
    private final long[] cameraSeeds = new long[camError.length];
    public static final double kOutlierWrongIdProb = 0.03;
    public static final double kOutlierCornerProb = 0.05;
    /** Corner move, as a fraction of the tag's mean side length in pixels. */
    public static final double kOutlierCornerMinFrac = 0.2, kOutlierCornerMaxFrac = 0.5;
    public final boolean outlier;
    public static final double kSlipAccel = 1.5; // m/s^2, traction limit stand-in
    public static final double kSlipSeconds = 0.15; // over-report per unit excess acceleration
    public final boolean slip;
    public static final double kCollisionMeanPeriodS = 8;
    public static final double kCollisionMinWheelSpeed = 0.1; // m/s, fastest module
    public static final double kPushDurationS = 0.3, kPushMinM = 0.1, kPushMaxM = 0.3, kPushMaxYawDeg = 10;
    public static final double kPinMinS = 0.2, kPinMaxS = 0.5;
    public final boolean collision;
    private final Random collisionRand;
    public int pushes, pins;
    private int eventStepsLeft; // > 0 while a push or pin is underway
    private boolean eventIsPin;
    private Translation2d pushVel = Translation2d.ZERO; // m/s
    private double pushYawRate; // rad/s
    private Translation2d lastWheelVel = Translation2d.ZERO;
    private final Random outlierRand;
    public int outlierWrongIds, outlierCorners;
    /** +1: nap runs toward +x (blue to red), -1: toward -x, 0: off. */
    public final int carpetDir;

    public final double gyroScale, gyroDriftRadPerS;
    public final double[] wheelScale = {1, 1, 1, 1};
    public final double[] azimuthOffsetRad = new double[4];

    private final Random rand;

    public SimNoise(String spec, long seed) {
        Set<String> on =
                Arrays.stream(spec.split(",")).map(String::trim).collect(Collectors.toSet());
        boolean all = on.contains("all");
        gyro = all || on.contains("gyro");
        quant = all || on.contains("quant");
        wear = all || on.contains("wear");
        cam = on.contains("cam");
        outlier = on.contains("outlier");
        outlierRand = new Random(seed + 2_000_003);
        slip = on.contains("slip");
        collision = on.contains("collision");
        collisionRand = new Random(seed + 3_000_017);
        // Separate stream so adding this source leaves every other source's values unchanged
        var camRand = new Random(seed + 1_000_003);
        for (int i = 0; i < camError.length; i++) {
            var tr = new Translation3d(camRand.nextGaussian(), camRand.nextGaussian(), camRand.nextGaussian()).times(kCamTransSigmaM);
            double r = Units.degreesToRadians(kCamRotSigmaDeg);
            var rot = new Rotation3d(camRand.nextGaussian() * r, camRand.nextGaussian() * r, camRand.nextGaussian() * r);
            camError[i] = cam ? new Transform3d(tr, rot) : Transform3d.ZERO;
        }
        var cameraSeedRand = new Random(seed + 4_000_003);
        for (int i = 0; i < cameraSeeds.length; i++) cameraSeeds[i] = cameraSeedRand.nextLong();
        wearFraction = wear ? Double.parseDouble(System.getenv().getOrDefault("SIM_WEAR_PCT", "5")) / 100 : 0;
        wheel = all || on.contains("wheel");
        azimuth = all || on.contains("azimuth");
        carpetDir = on.contains("carpet-") ? -1 : (all || on.contains("carpet+")) ? 1 : 0;

        // Always draw every value in the same order so a source's values don't depend on which
        // other sources are enabled.
        rand = new Random(seed);
        double gs = rand.nextGaussian() * kGyroScaleSigma;
        double gd = rand.nextGaussian() * Units.degreesToRadians(kGyroDriftSigmaDegPerMin) / 60;
        double[] ws = new double[4], az = new double[4];
        for (int i = 0; i < 4; i++) {
            ws[i] = 1 + rand.nextGaussian() * kWheelScaleSigma;
            az[i] = Units.degreesToRadians(rand.nextGaussian() * kAzimuthOffsetSigmaDeg);
        }
        gyroScale = gyro ? gs : 0;
        gyroDriftRadPerS = gyro ? gd : 0;
        for (int i = 0; i < 4; i++) {
            if (wheel) wheelScale[i] = ws[i];
            wheelScale[i] /= 1 - wearFraction; // worn tread: reported distance > actual
            if (azimuth) azimuthOffsetRad[i] = az[i];
        }
    }

    public static SimNoise fromEnv() {
        String spec = System.getenv().getOrDefault("SIM_NOISE", "none");
        long seed = Long.parseLong(System.getenv().getOrDefault("SIM_SEED", "1"));
        return new SimNoise(spec, seed);
    }

    /** Seed for photonlib's pixel noise and latency on camera i (SimCameraProperties.setRandomSeed). */
    public long cameraSeed(int i) {
        return cameraSeeds[i];
    }

    /** One step of gyro angle random walk, radians. */
    public double gyroArwStep(double dt) {
        return gyro ? rand.nextGaussian() * Units.degreesToRadians(kGyroArwDegPerSqrtS) * Math.sqrt(dt) : 0;
    }

    /**
     * slip: where the robot really ends up this step. {@code after} is where the drive sim moved it
     * (wheels gripping) and {@code wheelVel} the wheels' field-frame translational velocity.
     */
    public Pose2d slip(Pose2d after, Translation2d wheelVel, double dt) {
        var accel = wheelVel.minus(lastWheelVel).div(dt);
        lastWheelVel = wheelVel;
        double a = accel.getNorm();
        if (!slip || a <= kSlipAccel) return after;
        // The true robot lags the wheels along the acceleration: it moves less than the encoders
        // report when launching and more (slides on) when braking
        return new Pose2d(
                after.getTranslation().minus(accel.times(kSlipSeconds * (a - kSlipAccel) / a * dt)),
                after.getRotation());
    }

    /**
     * collision: where the robot really ends up this step. {@code before} is the true pose at the
     * start of the step, {@code after} where the drive sim (and slip) moved it, and {@code
     * wheelSpeed} the fastest module's wheel speed in m/s, so spinning in place counts as moving.
     */
    public Pose2d collide(Pose2d before, Pose2d after, double wheelSpeed, double dt) {
        if (!collision) return after;
        if (eventStepsLeft == 0 && wheelSpeed > kCollisionMinWheelSpeed
                && collisionRand.nextDouble() < dt / kCollisionMeanPeriodS) {
            eventIsPin = collisionRand.nextBoolean();
            if (eventIsPin) {
                double pinS = kPinMinS + collisionRand.nextDouble() * (kPinMaxS - kPinMinS);
                eventStepsLeft = Math.max(1, (int) Math.round(pinS / dt));
                pins++;
            } else {
                double dir = collisionRand.nextDouble() * 2 * Math.PI;
                double dist = kPushMinM + collisionRand.nextDouble() * (kPushMaxM - kPushMinM);
                double yaw = Units.degreesToRadians((2 * collisionRand.nextDouble() - 1) * kPushMaxYawDeg);
                // Whole steps, so the push covers exactly dist and yaw
                eventStepsLeft = Math.max(1, (int) Math.round(kPushDurationS / dt));
                double pushS = eventStepsLeft * dt;
                pushVel = new Translation2d(dist / pushS, Rotation2d.fromRadians(dir));
                pushYawRate = yaw / pushS;
                pushes++;
            }
        }
        if (eventStepsLeft == 0) return after;
        eventStepsLeft--;
        if (eventIsPin) return before;
        return new Pose2d(after.getTranslation().plus(pushVel.times(dt)),
                after.getRotation().plus(Rotation2d.fromRadians(pushYawRate * dt)));
    }

    /** Forget the previous wheel velocity and any event underway, e.g. after a pose reset. */
    public void resetContact() {
        lastWheelVel = Translation2d.ZERO;
        eventStepsLeft = 0;
    }

    /**
     * outlier: corrupts {@code corners} ([x0 y0 .. x3 y3], pixels) in place and returns the ID to
     * report, which may name a different tag in {@code layout}.
     */
    public int corruptDetection(int id, double[] corners, Field layout) {
        if (!outlier) return id;
        if (outlierRand.nextDouble() < kOutlierWrongIdProb) {
            int wrong = id + (outlierRand.nextBoolean() ? 1 : -1);
            if (layout.getTagPose(wrong).isEmpty()) wrong = 2 * id - wrong;
            if (layout.getTagPose(wrong).isPresent()) {
                id = wrong;
                outlierWrongIds++;
            }
        }
        if (outlierRand.nextDouble() < kOutlierCornerProb) {
            int i = outlierRand.nextInt(4);
            double side = 0;
            for (int k = 0; k < 4; k++) {
                int n = (k + 1) % 4;
                side += Math.hypot(corners[2 * n] - corners[2 * k], corners[2 * n + 1] - corners[2 * k + 1]) / 4;
            }
            int winding = (int) Math.signum(signedArea(corners));
            double x = corners[2 * i], y = corners[2 * i + 1];
            // Redraw until the quad stays convex with its winding; give up (leave it clean) after
            // a few tries, which only a degenerate quad needs
            for (int tries = 0; tries < 20; tries++) {
                double a = outlierRand.nextDouble() * 2 * Math.PI;
                double r = side * (kOutlierCornerMinFrac
                        + outlierRand.nextDouble() * (kOutlierCornerMaxFrac - kOutlierCornerMinFrac));
                corners[2 * i] = x + r * Math.cos(a);
                corners[2 * i + 1] = y + r * Math.sin(a);
                if (winding != 0 && isConvex(corners, winding)) {
                    outlierCorners++;
                    return id;
                }
            }
            corners[2 * i] = x;
            corners[2 * i + 1] = y;
        }
        return id;
    }

    /** Shoelace area of the quad [x0 y0 .. x3 y3], positive when counter-clockwise in x-right y-up. */
    static double signedArea(double[] c) {
        double a = 0;
        for (int k = 0; k < 4; k++) {
            int n = (k + 1) % 4;
            a += c[2 * k] * c[2 * n + 1] - c[2 * n] * c[2 * k + 1];
        }
        return a / 2;
    }

    /** Every turn of the quad has the sign {@code winding}: convex, not self-intersecting, same winding. */
    static boolean isConvex(double[] c, int winding) {
        for (int k = 0; k < 4; k++) {
            int n = (k + 1) % 4, m = (k + 2) % 4;
            double cross = (c[2 * n] - c[2 * k]) * (c[2 * m + 1] - c[2 * n + 1])
                    - (c[2 * n + 1] - c[2 * k + 1]) * (c[2 * m] - c[2 * n]);
            if (Math.signum(cross) != winding) return false;
        }
        return true;
    }

    @Override
    public String toString() {
        return String.format(
                "gyro=%b(scale=%.4f drift=%.3fdeg/min) wheel=%b%s azimuth=%b%s carpet=%d(%.2f) quant=%b wear=%.1f%% cam=%s outlier=%b slip=%b collision=%b",
                gyro,
                gyroScale,
                Units.radiansToDegrees(gyroDriftRadPerS) * 60,
                wheel,
                Arrays.toString(wheelScale),
                azimuth,
                Arrays.toString(Arrays.stream(azimuthOffsetRad).map(Units::radiansToDegrees).toArray()),
                carpetDir,
                kCarpetFraction,
                quant,
                wearFraction * 100,
                cam ? Arrays.toString(camError) : "false",
                outlier,
                slip,
                collision);
    }
}
