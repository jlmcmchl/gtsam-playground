package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class SimNoiseTest {
    static final double kDt = 0.02;

    /** Spinning in place: no translational velocity, but the wheels are moving. */
    @Test
    void collisionsFireWhileSpinningInPlace() {
        var noise = new SimNoise("collision", 1);
        var pose = new Pose2d();
        for (int i = 0; i < 60 / kDt; i++) {
            var next = new Pose2d(pose.getTranslation(), pose.getRotation().plus(Rotation2d.fromRadians(2 * kDt)));
            pose = noise.collide(pose, next, 0.7, kDt);
        }
        assertTrue(noise.pushes + noise.pins > 0, "no collision in 60 s of spinning");
    }

    @Test
    void noCollisionsWhileWheelsAreStill() {
        var noise = new SimNoise("collision", 1);
        var pose = new Pose2d(1, 2, Rotation2d.ZERO);
        for (int i = 0; i < 300 / kDt; i++) pose = noise.collide(pose, pose, 0, kDt);
        assertEquals(0, noise.pushes + noise.pins);
    }

    /** A push lasts round(kPushDurationS / dt) steps and moves the robot by its drawn distance. */
    @Test
    void pushLastsWholeStepsAndCoversItsDistance() {
        for (long seed = 1; seed <= 20; seed++) {
            var noise = new SimNoise("collision", seed);
            var pose = new Pose2d();
            // Wheels driving, robot held still by the caller, until a push starts (pins leave it put)
            while (noise.pushes == 0) pose = noise.collide(pose, pose, 1.0, kDt);
            var start = new Pose2d();
            int steps = 1;
            while (true) {
                // Wheels stopped, so no new event starts
                var next = noise.collide(pose, pose, 0, kDt);
                if (next.equals(pose)) break;
                pose = next;
                steps++;
            }
            assertEquals(Math.round(SimNoise.kPushDurationS / kDt), steps, "seed " + seed);
            double dist = pose.getTranslation().getDistance(start.getTranslation());
            assertTrue(dist >= SimNoise.kPushMinM - 1e-9 && dist <= SimNoise.kPushMaxM + 1e-9, "dist " + dist);
        }
    }

    /**
     * Slip moves the true pose against the acceleration: behind the wheels when launching, ahead of
     * them when braking, so a launch and a matching stop cancel.
     */
    @Test
    void slipLagsWhenLaunchingAndLeadsWhenBraking() {
        var noise = new SimNoise("slip", 1);
        double v = 0;
        double odomX = 0;
        var truth = new Pose2d();
        double minErr = 0; // truth - odometry along x
        int ramp = (int) Math.round(2.0 / 3.0 / kDt); // 0 -> 2 m/s at 3 m/s^2
        int cruise = 50;
        for (int i = 0; i < 2 * ramp + cruise; i++) {
            double a = i < ramp ? 3 : i < ramp + cruise ? 0 : -3;
            v += a * kDt;
            odomX += v * kDt;
            var after = new Pose2d(truth.getX() + v * kDt, 0, truth.getRotation());
            truth = noise.slip(after, new Translation2d(v, 0), kDt);
            minErr = Math.min(minErr, truth.getX() - odomX);
        }
        assertTrue(minErr < -0.05, "launch should leave the robot behind the wheels: " + minErr);
        assertEquals(0, truth.getX() - odomX, 1e-9);
    }
}
