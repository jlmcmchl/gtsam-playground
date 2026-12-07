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
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package frc.robot.subsystems.drivetrain;

import static frc.robot.Constants.Swerve.*;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.util.Units;
import org.wpilib.hardware.imu.OnboardIMU;
import frc.robot.SimNoise;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.telemetry.Telemetry;
import frc.robot.Robot;

public class SwerveDrive {
    // Construct the swerve modules with their respective constants.
    // The SwerveModule class will handle all the details of controlling the modules.
    private final SwerveModule[] swerveMods = {
        new SwerveModule(ModuleConstants.FL),
        new SwerveModule(ModuleConstants.FR),
        new SwerveModule(ModuleConstants.BL),
        new SwerveModule(ModuleConstants.BR)
    };

    // The kinematics for translating between robot chassis speeds and module states.
    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    swerveMods[0].getModuleConstants().centerOffset,
                    swerveMods[1].getModuleConstants().centerOffset,
                    swerveMods[2].getModuleConstants().centerOffset,
                    swerveMods[3].getModuleConstants().centerOffset);

    private final OnboardIMU gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

    // The robot pose estimator for tracking swerve odometry and applying vision corrections.
    private final SwerveDrivePoseEstimator poseEstimator;

    private ChassisVelocities targetChassisSpeeds = new ChassisVelocities();

    // ----- Simulation
    private final SwerveDriveSim swerveDriveSim;
    private double totalCurrentDraw = 0;
    private final SimNoise noise;
    // True heading, unwrapped, and the gyro's accumulated error on top of it
    private double trueYawUnwrapped = 0;
    private double gyroErrorRad = 0;
    private Pose2d lastTruePose = new Pose2d();
    // What an accelerometer would read (field frame), and the true velocity it's derived from
    private Translation2d accelField = Translation2d.ZERO, lastTrueVel = Translation2d.ZERO;
    // Slip detector: velocity from the accelerometer, leaking toward the wheels' velocity
    // kSlipVelErrThreshold: wheel vs accelerometer velocity error (m/s) that gives scale 1
    private static final double kSlipLeakS = 0.5, kSlipVelErrThreshold = 0.1;
    private Translation2d imuVel = Translation2d.ZERO, lastWheelVel = Translation2d.ZERO;
    private double slipScale = 1;
    // For the odometry twist sent to gtsam
    private SwerveModulePosition[] lastOdomPositions;
    private Rotation2d lastOdomGyro;

    public SwerveDrive(SimNoise noise) {
        this.noise = noise;
        for (var m : swerveMods) {
            if (noise.quant) {
                m.setResolution(
                        kWheelCircumference / (SimNoise.kDriveCountsPerMotorRevQuant * kDriveGearRatio),
                        SimNoise.kSteerRadPerCountQuant);
            } else {
                m.setResolution(SimNoise.kFineResolution, SimNoise.kFineResolution);
            }
        }
        // Define the standard deviations for the pose estimator, which determine how fast the pose
        // estimate converges to the vision measurement. This should depend on the vision measurement
        // noise
        // and how many or how frequently vision measurements are applied to the pose estimator.
        var stateStdDevs = VecBuilder.fill(0.1, 0.1, 0.1);
        var visionStdDevs = VecBuilder.fill(1, 1, 1);
        poseEstimator =
                new SwerveDrivePoseEstimator(
                        kinematics,
                        getGyroYaw(),
                        getModulePositions(),
                        new Pose2d(),
                        stateStdDevs,
                        visionStdDevs);

        // ----- Simulation
        swerveDriveSim =
                new SwerveDriveSim(
                        kDriveFF,
                        DCMotor.getFalcon500(1),
                        kDriveGearRatio,
                        kWheelDiameter / 2.0,
                        kSteerFF,
                        DCMotor.getFalcon500(1),
                        kSteerGearRatio,
                        kinematics);
    }

    public void periodic() {
        for (SwerveModule module : swerveMods) {
            module.periodic();
        }

        // Update the odometry of the swerve drive using the wheel encoders and gyro.
        poseEstimator.update(getGyroYaw(), getModulePositions());

        // Slip detector: the wheels and the accelerometer disagree about velocity when the wheels
        // slip or the robot is pushed or pinned. The leak keeps accelerometer drift from building
        // up.
        // ponytail: noiseless accelerometer. On a robot, estimate the accelerometer bias while
        // stopped, raise kSlipVelErrThreshold above its noise, add a module-disagreement check
        // and cap the scale
        var v = getChassisSpeeds();
        var wheelVelNow = new Translation2d(v.vx, v.vy).rotateBy(getGyroYaw());
        // The sim's accelerometer is differenced from poses, i.e. from mean velocity over a step
        var wheelVelMean = wheelVelNow.plus(lastWheelVel).div(2);
        lastWheelVel = wheelVelNow;
        double dt = Robot.DEFAULT_PERIOD;
        imuVel = imuVel.plus(accelField.times(dt))
                .plus(wheelVelMean.minus(imuVel).times(dt / kSlipLeakS));
        slipScale = Math.max(1, wheelVelMean.minus(imuVel).getNorm() / kSlipVelErrThreshold);
    }

    /** How much less to trust this step's wheel translation (>= 1), from the slip detector. */
    public double getSlipScale() {
        return slipScale;
    }

    /**
     * Basic drive control. A target field-relative ChassisVelocities (vx, vy, omega) is converted to
     * specific swerve module states.
     *
     * @param vxMeters X velocity (forwards/backwards)
     * @param vyMeters Y velocity (strafe left/right)
     * @param omegaRadians Angular velocity (rotation CCW+)
     */
    public void drive(double vxMeters, double vyMeters, double omegaRadians) {
        var targetChassisSpeeds =
                new ChassisVelocities(vxMeters, vyMeters, omegaRadians).toRobotRelative(getHeading());
        setChassisSpeeds(targetChassisSpeeds, true, false);
    }

    /**
     * Command the swerve drive to the desired chassis speeds by converting them to swerve module
     * states and using {@link #setModuleStates(SwerveModuleVelocity[], boolean)}.
     *
     * @param targetChassisSpeeds Target robot-relative chassis speeds (vx, vy, omega).
     * @param openLoop If swerve modules should use feedforward only and ignore velocity feedback
     *     control.
     * @param steerInPlace If modules should steer to the target angle when target velocity is 0.
     */
    public void setChassisSpeeds(
            ChassisVelocities targetChassisSpeeds, boolean openLoop, boolean steerInPlace) {
        setModuleStates(kinematics.toSwerveModuleVelocities(targetChassisSpeeds), openLoop, steerInPlace);
        this.targetChassisSpeeds = targetChassisSpeeds;
    }

    /**
     * Command the swerve modules to the desired states. Velocities exceeding the maximum speed will
     * be desaturated (while preserving the ratios between modules).
     *
     * @param openLoop If swerve modules should use feedforward only and ignore velocity feedback
     *     control.
     * @param steerInPlace If modules should steer to the target angle when target velocity is 0.
     */
    public void setModuleStates(
            SwerveModuleVelocity[] desiredStates, boolean openLoop, boolean steerInPlace) {
        desiredStates = SwerveDriveKinematics.desaturateWheelVelocities(desiredStates, kMaxLinearSpeed);
        for (int i = 0; i < swerveMods.length; i++) {
            swerveMods[i].setDesiredState(desiredStates[i], openLoop, steerInPlace);
        }
    }

    /**
     * Drive with field-relative speeds using the simulator's true heading, so scripted scenarios
     * follow the same path regardless of odometry error.
     */
    public void driveTrueFieldRelative(double vx, double vy, double omega) {
        setChassisSpeeds(
                new ChassisVelocities(vx, vy, omega).toRobotRelative(getSimPose().getRotation()),
                true,
                false);
    }

    /**
     * Odometry motion since the last call, as a real robot would compute it: translation from wheel
     * encoders, rotation from the gyro.
     */
    public Twist2d getOdomTwist() {
        var now = getModulePositions();
        var gyroNow = getGyroYaw();
        var t = kinematics.toTwist2d(lastOdomPositions, now);
        double dtheta = gyroNow.minus(lastOdomGyro).getRadians();
        lastOdomPositions = now;
        lastOdomGyro = gyroNow;
        return new Twist2d(t.dx, t.dy, dtheta);
    }

    /** Stop the swerve drive. */
    public void stop() {
        drive(0, 0, 0);
    }

    /** See {@link SwerveDrivePoseEstimator#addVisionMeasurement(Pose2d, double)}. */
    public void addVisionMeasurement(Pose2d visionMeasurement, double timestampSeconds) {
        poseEstimator.addVisionMeasurement(visionMeasurement, timestampSeconds);
    }

    /** See {@link SwerveDrivePoseEstimator#addVisionMeasurement(Pose2d, double, Matrix)}. */
    public void addVisionMeasurement(
            Pose2d visionMeasurement, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        poseEstimator.addVisionMeasurement(visionMeasurement, timestampSeconds, stdDevs);
    }

    /**
     * Reset the estimated pose of the swerve drive on the field.
     *
     * @param pose New robot pose.
     * @param resetSimPose If the simulated robot pose should also be reset. This effectively
     *     teleports the robot and should only be used during the setup of the simulation world.
     */
    public void resetPose(Pose2d pose, boolean resetSimPose) {
        if (resetSimPose) {
            swerveDriveSim.reset(pose, false);
            // we shouldnt realistically be resetting pose after startup, but we will handle it anyway for
            // testing
            for (int i = 0; i < swerveMods.length; i++) {
                swerveMods[i].simulationUpdate(0, 0, 0, 0, 0, 0);
            }
            OnboardIMUSim.setYaw(pose.getRotation().getRadians());
            OnboardIMUSim.setGyroRateZ(0);
            trueYawUnwrapped = pose.getRotation().getRadians();
            gyroErrorRad = 0;
            lastTruePose = pose;
            noise.resetContact();
        }
        lastOdomPositions = getModulePositions();
        lastOdomGyro = getGyroYaw();

        poseEstimator.resetPosition(getGyroYaw(), getModulePositions(), pose);
    }

    /** Get the estimated pose of the swerve drive on the field. */
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /** The heading of the swerve drive's estimated pose on the field. */
    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    /** Raw gyro yaw (this may not match the field heading!). */
    public Rotation2d getGyroYaw() {
        return gyro.getRotation2d();
    }

    /** Get the chassis speeds of the robot (vx, vy, omega) from the swerve module states. */
    public ChassisVelocities getChassisSpeeds() {
        return kinematics.toChassisVelocities(getModuleStates());
    }

    /**
     * Get the SwerveModuleVelocity of each swerve module (speed, angle). The returned array order
     * matches the kinematics module order.
     */
    public SwerveModuleVelocity[] getModuleStates() {
        return new SwerveModuleVelocity[] {
            swerveMods[0].getState(),
            swerveMods[1].getState(),
            swerveMods[2].getState(),
            swerveMods[3].getState()
        };
    }

    /**
     * Get the SwerveModulePosition of each swerve module (position, angle). The returned array order
     * matches the kinematics module order.
     */
    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            swerveMods[0].getPosition(),
            swerveMods[1].getPosition(),
            swerveMods[2].getPosition(),
            swerveMods[3].getPosition()
        };
    }

    /**
     * Get the Pose2d of each swerve module based on kinematics and current robot pose. The returned
     * array order matches the kinematics module order.
     */
    public Pose2d[] getModulePoses() {
        Pose2d[] modulePoses = new Pose2d[swerveMods.length];
        for (int i = 0; i < swerveMods.length; i++) {
            var module = swerveMods[i];
            modulePoses[i] =
                    getPose()
                            .transformBy(
                                    new Transform2d(
                                            module.getModuleConstants().centerOffset, module.getAbsoluteHeading()));
        }
        return modulePoses;
    }

    /** Log various drivetrain values to the dashboard. */
    public void log() {
        String table = "Drive/";
        Pose2d pose = getPose();
        Telemetry.log(table + "X", pose.getX());
        Telemetry.log(table + "Y", pose.getY());
        Telemetry.log(table + "Heading", pose.getRotation().getDegrees());
        ChassisVelocities chassisSpeeds = getChassisSpeeds();
        Telemetry.log(table + "VX", chassisSpeeds.vx);
        Telemetry.log(table + "VY", chassisSpeeds.vy);
        Telemetry.log(
                table + "Omega Degrees", Math.toDegrees(chassisSpeeds.omega));
        Telemetry.log(table + "Target VX", targetChassisSpeeds.vx);
        Telemetry.log(table + "Target VY", targetChassisSpeeds.vy);
        Telemetry.log(
                table + "Target Omega Degrees", Math.toDegrees(targetChassisSpeeds.omega));

        for (SwerveModule module : swerveMods) {
            module.log();
        }
    }

    // ----- Simulation

    public void simulationPeriodic() {
        // Pass commanded motor voltages into swerve drive simulation
        double[] driveInputs = new double[swerveMods.length];
        double[] steerInputs = new double[swerveMods.length];
        for (int i = 0; i < swerveMods.length; i++) {
            driveInputs[i] = swerveMods[i].getDriveVoltage();
            steerInputs[i] = swerveMods[i].getSteerVoltage();
        }
        swerveDriveSim.setDriveInputs(driveInputs);
        swerveDriveSim.setSteerInputs(steerInputs);

        // Simulate one timestep
        swerveDriveSim.update(Robot.DEFAULT_PERIOD);

        // Carpet nap: the robot really travels farther with the nap and less against it, which the
        // wheel encoders can't see. Nap runs along the field's long (x) axis.
        if (noise.carpetDir != 0) {
            var p = swerveDriveSim.getPose();
            var d = p.getTranslation().minus(lastTruePose.getTranslation());
            double len = d.getNorm();
            if (len > 1e-9) {
                double cosToNap = noise.carpetDir * d.getX() / len;
                var extra = d.times(SimNoise.kCarpetFraction * cosToNap);
                swerveDriveSim.reset(
                        new Pose2d(p.getTranslation().plus(extra), p.getRotation()), true);
            }
        }
        // Yaw that slip and collisions add on top of the wheels' omega, for the gyro rate below
        double contactYaw = 0;
        if (noise.slip || noise.collision) {
            var p = swerveDriveSim.getPose();
            var moduleStates = swerveDriveSim.getModuleStates();
            var v = kinematics.toChassisVelocities(moduleStates);
            var wheelVel = new Translation2d(v.vx, v.vy).rotateBy(p.getRotation());
            double wheelSpeed = 0;
            for (var m : moduleStates) wheelSpeed = Math.max(wheelSpeed, Math.abs(m.velocity));
            var q = noise.slip(p, wheelVel, Robot.DEFAULT_PERIOD);
            q = noise.collide(lastTruePose, q, wheelSpeed, Robot.DEFAULT_PERIOD);
            contactYaw = q.getRotation().minus(p.getRotation()).getRadians();
            swerveDriveSim.reset(q, true);
        }
        var truePose = swerveDriveSim.getPose();
        double dYaw = truePose.getRotation().minus(lastTruePose.getRotation()).getRadians();
        var trueVel =
                truePose.getTranslation().minus(lastTruePose.getTranslation()).div(Robot.DEFAULT_PERIOD);
        accelField = trueVel.minus(lastTrueVel).div(Robot.DEFAULT_PERIOD);
        lastTrueVel = trueVel;
        lastTruePose = truePose;

        // Update module and gyro values with simulated values
        var driveStates = swerveDriveSim.getDriveStates();
        var steerStates = swerveDriveSim.getSteerStates();
        totalCurrentDraw = 0;
        double[] driveCurrents = swerveDriveSim.getDriveCurrentDraw();
        for (double current : driveCurrents) totalCurrentDraw += current;
        double[] steerCurrents = swerveDriveSim.getSteerCurrentDraw();
        for (double current : steerCurrents) totalCurrentDraw += current;
        for (int i = 0; i < swerveMods.length; i++) {
            // Wheel scale error: encoder distance is off by a per-module factor. Azimuth offset:
            // the steer encoder's zero is off, so the controller really points the wheel wrong.
            double drivePos = driveStates.get(i).get(0, 0) * noise.wheelScale[i];
            double driveRate = driveStates.get(i).get(1, 0) * noise.wheelScale[i];
            double steerPos = steerStates.get(i).get(0, 0) + noise.azimuthOffsetRad[i];
            double steerRate = steerStates.get(i).get(1, 0);
            swerveMods[i].simulationUpdate(
                    drivePos, driveRate, driveCurrents[i], steerPos, steerRate, steerCurrents[i]);
        }

        // Gyro: scale error on rotation, constant bias drift, and angle random walk
        double dt = Robot.DEFAULT_PERIOD;
        trueYawUnwrapped += dYaw;
        gyroErrorRad +=
                noise.gyroScale * dYaw + noise.gyroDriftRadPerS * dt + noise.gyroArwStep(dt);
        double omega = swerveDriveSim.getOmegaRadsPerSec() + contactYaw / dt;
        OnboardIMUSim.setGyroRateZ(omega * (1 + noise.gyroScale));
        OnboardIMUSim.setYaw(trueYawUnwrapped + gyroErrorRad);
    }

    /**
     * The "actual" pose of the robot on the field used in simulation. This is different from the
     * swerve drive's estimated pose.
     */
    public Pose2d getSimPose() {
        return swerveDriveSim.getPose();
    }

    public double getCurrentDraw() {
        return totalCurrentDraw;
    }
}
