package frc.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Scripted motions. Velocities are field-relative (vx, vy in m/s, omega in rad/s) as a function of
 * time since the scenario started, and are applied using the robot's true heading. The field's
 * long axis is x, which is also the carpet nap axis.
 */
public enum Scenario {
    /** Back and forth along the long axis (along the nap), heading fixed. */
    STRAIGHT(new Pose2d(3.5, 2.0, Rotation2d.ZERO), 30) {
        @Override
        double[] velocity(double t) {
            return new double[] {3.0 * Math.sin(2 * Math.PI * t / 10), 0, 0};
        }
    },
    /** Back and forth across the field (across the nap), heading fixed. */
    STRAFE(new Pose2d(3.5, 1.5, Rotation2d.ZERO), 30) {
        @Override
        double[] velocity(double t) {
            return new double[] {0, 2.0 * Math.sin(2 * Math.PI * t / 8), 0};
        }
    },
    /** Spin in place. */
    SPIN(new Pose2d(3.0, 2.0, Rotation2d.ZERO), 30) {
        @Override
        double[] velocity(double t) {
            return new double[] {0, 0, 2.0};
        }
    },
    /** Sit still. */
    STATIONARY(new Pose2d(3.0, 2.0, Rotation2d.fromRadians(0.5)), 30) {
        @Override
        double[] velocity(double t) {
            return new double[] {0, 0, 0};
        }
    },
    /**
     * A 3 m square at a fixed heading: each side starts and ends at rest (sin^2 speed profile,
     * 2 m/s peak) with a 0.5 s stop at every corner. Sides alternate along and across the nap.
     */
    SQUARE(new Pose2d(3.0, 1.5, Rotation2d.ZERO), 30) {
        static final double kSide = 3.0, kPeak = 2.0, kPause = 0.5;
        static final double kMove = 2 * kSide / kPeak; // integral of kPeak*sin^2 over kMove = kSide

        @Override
        double[] velocity(double t) {
            double leg = kMove + kPause;
            int side = (int) (t / leg) % 4;
            double u = t % leg;
            if (u >= kMove) return new double[] {0, 0, 0};
            double v = kPeak * Math.pow(Math.sin(Math.PI * u / kMove), 2);
            return switch (side) {
                case 0 -> new double[] {v, 0, 0};
                case 1 -> new double[] {0, v, 0};
                case 2 -> new double[] {-v, 0, 0};
                default -> new double[] {0, -v, 0};
            };
        }
    },
    /** Figure-8 around mid-field while rotating. */
    MIXED(new Pose2d(8.27, 4.0, Rotation2d.ZERO), 30) {
        @Override
        double[] velocity(double t) {
            double w = 2 * Math.PI / 15;
            return new double[] {2.5 * Math.cos(w * t), 2.5 * Math.cos(2 * w * t), 1.0};
        }
    };

    public final Pose2d start;
    public final double durationSeconds;

    Scenario(Pose2d start, double durationSeconds) {
        this.start = start;
        this.durationSeconds = durationSeconds;
    }

    abstract double[] velocity(double t);

    public static Scenario fromEnv() {
        return valueOf(System.getenv().getOrDefault("SIM_SCENARIO", "STRAIGHT").toUpperCase());
    }
}
