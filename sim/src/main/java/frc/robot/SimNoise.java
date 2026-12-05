package frc.robot;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import java.util.Arrays;
import java.util.Random;
import java.util.Set;
import java.util.stream.Collectors;

/**
 * Odometry error sources for the sim. Each one corrupts what the sensors report (or, for carpet,
 * how the robot really moves) and can be enabled independently via the SIM_NOISE env var, a comma
 * separated list of: gyro, wheel, wear, azimuth, carpet+, carpet-, quant, all, cam, outlier, none (default none).
 *
 * <p>wear: every wheel's effective radius is SIM_WEAR_PCT (default 5) percent smaller than configured,
 * so odometry over-reports all travel by 1 / (1 - pct/100).
 *
 * <p>cam (not part of all): each camera's real mount differs from the configured robotToCam by a
 * random offset; frames are rendered from the real mount, estimators use the configured one.
 *
 * <p>outlier (not part of all): detections sent to gtsam-node are sometimes wrong. Per detection,
 * with probability kOutlierWrongIdProb the ID is off by one (a decode error naming a neighbouring
 * tag, so the frame looks plausible), and with probability kOutlierCornerProb one corner is moved
 * kOutlierCornerMinPx..kOutlierCornerMaxPx in a random direction (glare or an occluding edge pulling
 * the quad fit). The WPILib estimator still sees the clean frames.
 *
 * <p>Per-run constants are drawn once from SIM_SEED (default 1) so runs are repeatable.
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
    public static final double kOutlierWrongIdProb = 0.03;
    public static final double kOutlierCornerProb = 0.05;
    public static final double kOutlierCornerMinPx = 20, kOutlierCornerMaxPx = 60;
    public final boolean outlier;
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
        // Separate stream so adding this source leaves every other source's values unchanged
        var camRand = new Random(seed + 1_000_003);
        for (int i = 0; i < camError.length; i++) {
            var tr = new Translation3d(camRand.nextGaussian(), camRand.nextGaussian(), camRand.nextGaussian()).times(kCamTransSigmaM);
            double r = Units.degreesToRadians(kCamRotSigmaDeg);
            var rot = new Rotation3d(camRand.nextGaussian() * r, camRand.nextGaussian() * r, camRand.nextGaussian() * r);
            camError[i] = cam ? new Transform3d(tr, rot) : Transform3d.ZERO;
        }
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

    /** One step of gyro angle random walk, radians. */
    public double gyroArwStep(double dt) {
        return gyro ? rand.nextGaussian() * Units.degreesToRadians(kGyroArwDegPerSqrtS) * Math.sqrt(dt) : 0;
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
            double a = outlierRand.nextDouble() * 2 * Math.PI;
            double r = kOutlierCornerMinPx + outlierRand.nextDouble() * (kOutlierCornerMaxPx - kOutlierCornerMinPx);
            corners[2 * i] += r * Math.cos(a);
            corners[2 * i + 1] += r * Math.sin(a);
            outlierCorners++;
        }
        return id;
    }

    @Override
    public String toString() {
        return String.format(
                "gyro=%b(scale=%.4f drift=%.3fdeg/min) wheel=%b%s azimuth=%b%s carpet=%d(%.2f) quant=%b wear=%.1f%% cam=%s outlier=%b",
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
                outlier);
    }
}
