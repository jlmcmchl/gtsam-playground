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

package frc.robot;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.util.Nat;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;
import java.util.List;
import org.wpilib.math.util.Units;

public class Constants {
    public static class Vision {
        public record CameraSpec(String name, Transform3d robotToCam) {}

        /**
         * SIM_CAMERAS=3538: team 3538's 2026 robot (FRC2026 beta VisionConstants): four 1280x800
         * cameras, 92 degree diagonal FOV, no distortion. Default: the two cameras below.
         */
        public static final boolean k3538 = "3538".equals(System.getenv("SIM_CAMERAS"));

        // Front and back cameras, 30 cm up, pitched up 15 degrees
        public static final List<CameraSpec> kCameras =
                k3538
                        ? List.of(
                                cam3538("Front Left", 11.25, 8.05, -90 + 5.0),
                                cam3538("Front Right", 8.55, -12, 180 + 5.0),
                                cam3538("Back Right", -11.25, -8.05 + 0.25, 90 + 3.0),
                                cam3538("Back Left", -8.55, 12, 0 + 4.0))
                        : List.of(
                                new CameraSpec(
                                        "front",
                                        new Transform3d(
                                                new Translation3d(0.3, 0.0, 0.3),
                                                new Rotation3d(0, Units.degreesToRadians(-15), 0))),
                                new CameraSpec(
                                        "back",
                                        new Transform3d(
                                                new Translation3d(-0.3, 0.0, 0.3),
                                                new Rotation3d(0, Units.degreesToRadians(-15), Math.PI))));

        /** 3538 mount: 28.97 in up, pitched -10 degrees (WPILib convention, as in their code). */
        private static CameraSpec cam3538(String name, double xIn, double yIn, double yawDeg) {
            return new CameraSpec(
                    name,
                    new Transform3d(
                            new Translation3d(
                                    Units.inchesToMeters(xIn), Units.inchesToMeters(yIn), Units.inchesToMeters(28.97)),
                            new Rotation3d(0, Units.degreesToRadians(-10), Units.degreesToRadians(yawDeg))));
        }

        // Default: ~69 degree horizontal FOV with mild lens distortion, so the node's undistortion is used
        public static final int kResWidth = k3538 ? 1280 : 960;
        public static final int kResHeight = k3538 ? 800 : 720;
        // 3538: fx = fy from the 92 degree diagonal FOV, like SimCameraProperties.setCalibration
        private static final double kF3538 =
                Math.hypot(1280, 800) / 2 / Math.tan(Units.degreesToRadians(92) / 2);
        public static final Matrix<N3, N3> kIntrinsics =
                k3538
                        ? MatBuilder.fill(Nat.N3(), Nat.N3(), kF3538, 0, 640, 0, kF3538, 400, 0, 0, 1)
                        : MatBuilder.fill(Nat.N3(), Nat.N3(), 700, 0, 480, 0, 700, 360, 0, 0, 1);
        // OpenCV order: k1 k2 p1 p2 k3 k4 k5 k6
        public static final Matrix<N8, N1> kDistortion =
                k3538
                        ? new Matrix<>(Nat.N8(), Nat.N1())
                        : MatBuilder.fill(Nat.N8(), Nat.N1(), 0.05, -0.1, 0.0005, -0.0003, 0.03, 0, 0, 0);

        public static final Field kTagLayout =
                Field.loadField(Fields.DEFAULT_FIELD);
    }

    public static class Swerve {
        // Physical properties
        public static final double kTrackWidth = Units.inchesToMeters(18.5);
        public static final double kTrackLength = Units.inchesToMeters(18.5);
        public static final double kRobotWidth = Units.inchesToMeters(25 + 3.25 * 2);
        public static final double kRobotLength = Units.inchesToMeters(25 + 3.25 * 2);
        public static final double kMaxLinearSpeed = Units.feetToMeters(15.5);
        public static final double kMaxAngularSpeed = Units.rotationsToRadians(2);
        public static final double kWheelDiameter = Units.inchesToMeters(4);
        public static final double kWheelCircumference = kWheelDiameter * Math.PI;

        public static final double kDriveGearRatio = 6.75; // 6.75:1 SDS MK4 L2 ratio
        public static final double kSteerGearRatio = 12.8; // 12.8:1

        public static final double kDriveDistPerPulse = kWheelCircumference / 1024 / kDriveGearRatio;
        public static final double kSteerRadPerPulse = 2 * Math.PI / 1024;

        public enum ModuleConstants {
            FL( // Front left
                    1, 0, 0, 1, 1, 2, 3, 0, kTrackLength / 2, kTrackWidth / 2),
            FR( // Front Right
                    2, 2, 4, 5, 3, 6, 7, 0, kTrackLength / 2, -kTrackWidth / 2),
            BL( // Back Left
                    3, 4, 8, 9, 5, 10, 11, 0, -kTrackLength / 2, kTrackWidth / 2),
            BR( // Back Right
                    4, 6, 12, 13, 7, 14, 15, 0, -kTrackLength / 2, -kTrackWidth / 2);

            public final int moduleNum;
            public final int driveMotorID;
            public final int driveEncoderA;
            public final int driveEncoderB;
            public final int steerMotorID;
            public final int steerEncoderA;
            public final int steerEncoderB;
            public final double angleOffset;
            public final Translation2d centerOffset;

            private ModuleConstants(
                    int moduleNum,
                    int driveMotorID,
                    int driveEncoderA,
                    int driveEncoderB,
                    int steerMotorID,
                    int steerEncoderA,
                    int steerEncoderB,
                    double angleOffset,
                    double xOffset,
                    double yOffset) {
                this.moduleNum = moduleNum;
                this.driveMotorID = driveMotorID;
                this.driveEncoderA = driveEncoderA;
                this.driveEncoderB = driveEncoderB;
                this.steerMotorID = steerMotorID;
                this.steerEncoderA = steerEncoderA;
                this.steerEncoderB = steerEncoderB;
                this.angleOffset = angleOffset;
                centerOffset = new Translation2d(xOffset, yOffset);
            }
        }

        // Feedforward
        // Linear drive feed forward
        public static final SimpleMotorFeedforward kDriveFF =
                new SimpleMotorFeedforward( // real
                        0.25, // Voltage to break static friction
                        2.5, // Volts per meter per second
                        0.3 // Volts per meter per second squared
                        );
        // Steer feed forward
        public static final SimpleMotorFeedforward kSteerFF =
                new SimpleMotorFeedforward( // real
                        0.5, // Voltage to break static friction
                        0.25, // Volts per radian per second
                        0.01 // Volts per radian per second squared
                        );

        // PID
        public static final double kDriveKP = 1;
        public static final double kDriveKI = 0;
        public static final double kDriveKD = 0;

        public static final double kSteerKP = 20;
        public static final double kSteerKI = 0;
        public static final double kSteerKD = 0.25;
    }
}
