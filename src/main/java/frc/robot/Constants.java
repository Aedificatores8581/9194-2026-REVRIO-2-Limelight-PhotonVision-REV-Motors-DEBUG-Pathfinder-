package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {

    public enum MotorControllerType {
        NONE,
        SPARK_MAX,
        SPARK_FLEX,
        TALON_FX
    }

    public enum SteerSensorType {
        NONE,
        CANCODER,
        THROUGH_BORE_DUTY_CYCLE,
        ANALOG,
        INTEGRATED_MOTOR
    }

    public record ModuleConfigSpec(
        String name,
        int driveCanId,
        int steerCanId,
        int encoderId,
        double steerZeroOffsetRotations,
        Translation2d moduleOffsetMeters
    ) {}

    public static final class OperatorConstants {
        public static final int driverControllerPort = 0;
        public static final double driveDeadband = 0.1;
    }

    public static final class SwerveConstants {
        // --- CONTROLLER & SENSOR SELECTION (Plug in when known) ---
        public static final MotorControllerType driveMotorType = MotorControllerType.NONE;
        public static final MotorControllerType steerMotorType = MotorControllerType.NONE;
        public static final SteerSensorType steerSensorType = SteerSensorType.NONE;

        // --- ROBOT DIMENSIONS, MASS & PATHPLANNER PHYSICS (Plug in when known) ---
        public static final double robotWidthMeters = Units.inchesToMeters(30.0);
        public static final double robotLengthMeters = Units.inchesToMeters(30.0);
        public static final double robotMassKg = 55.0;
        public static final double robotMoiKgMetersSq = 4.5;
        public static final double wheelCoefficientOfFriction = 1.2;

        // --- WHEEL & MODULE GEOMETRY ---
        public static final double trackWidth = Units.inchesToMeters(26.5);
        public static final double wheelBase = Units.inchesToMeters(26.5);
        public static final double wheelDiameterMeters = Units.inchesToMeters(4.0);
        public static final double wheelRadiusMeters = wheelDiameterMeters / 2.0;
        public static final double wheelCircumferenceMeters = wheelDiameterMeters * Math.PI;

        // --- GEAR RATIOS (Plug in actual module gear ratios when known) ---
        public static final double driveGearRatio = 6.75;
        public static final double steerGearRatio = 150.0 / 7.0;

        // --- MODULE POSITIONS RELATIVE TO ROBOT CENTER (FL, FR, BL, BR) ---
        public static final Translation2d flModuleOffset = new Translation2d(wheelBase / 2.0, trackWidth / 2.0);
        public static final Translation2d frModuleOffset = new Translation2d(wheelBase / 2.0, -trackWidth / 2.0);
        public static final Translation2d blModuleOffset = new Translation2d(-wheelBase / 2.0, trackWidth / 2.0);
        public static final Translation2d brModuleOffset = new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0);

        public static final SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(
            flModuleOffset,
            frModuleOffset,
            blModuleOffset,
            brModuleOffset
        );

        // --- SPEED, POWER & CURRENT LIMITS ---
        public static final double maxSpeedMetersPerSecond = 4.5;
        public static final double maxAngularSpeedRadiansPerSecond = Math.PI * 2.0;
        public static final double drivePowerScaling = 1.0;

        public static final int driveCurrentLimit = 40;
        public static final int steerCurrentLimit = 25;

        // --- PID GAINS (Tune on robot when known) ---
        public static final double steerKP = 0.5;
        public static final double steerKI = 0.0;
        public static final double steerKD = 0.0;

        public static final double driveKP = 0.0;
        public static final double driveKI = 0.0;
        public static final double driveKD = 0.0;

        // --- MOTOR & ENCODER INVERSIONS ---
        public static final boolean driveMotorsInverted = false;
        public static final boolean steerMotorsInverted = false;
        public static final boolean steerEncodersInverted = false;

        // --- FRONT LEFT MODULE (Plug in IDs & zero offset when known) ---
        public static final int flDriveCanId = 7;
        public static final int flSteerCanId = 8;
        public static final int flEncoderId = -1;
        public static final double flSteerZeroOffsetRotations = 0.0;

        // --- FRONT RIGHT MODULE (Plug in IDs & zero offset when known) ---
        public static final int frDriveCanId = 5;
        public static final int frSteerCanId = 6;
        public static final int frEncoderId = -1;
        public static final double frSteerZeroOffsetRotations = 0.0;

        // --- BACK LEFT MODULE (Plug in IDs & zero offset when known) ---
        public static final int blDriveCanId = 1;
        public static final int blSteerCanId = 2;
        public static final int blEncoderId = -1;
        public static final double blSteerZeroOffsetRotations = 0.0;

        // --- BACK RIGHT MODULE (Plug in IDs & zero offset when known) ---
        public static final int brDriveCanId = 3;
        public static final int brSteerCanId = 4;
        public static final int brEncoderId = -1;
        public static final double brSteerZeroOffsetRotations = 0.0;

        public static final ModuleConfigSpec[] moduleSpecs = new ModuleConfigSpec[] {
            new ModuleConfigSpec("FL", flDriveCanId, flSteerCanId, flEncoderId, flSteerZeroOffsetRotations, flModuleOffset),
            new ModuleConfigSpec("FR", frDriveCanId, frSteerCanId, frEncoderId, frSteerZeroOffsetRotations, frModuleOffset),
            new ModuleConfigSpec("BL", blDriveCanId, blSteerCanId, blEncoderId, blSteerZeroOffsetRotations, blModuleOffset),
            new ModuleConfigSpec("BR", brDriveCanId, brSteerCanId, brEncoderId, brSteerZeroOffsetRotations, brModuleOffset)
        };

        // --- GYRO (Plug in Pigeon 2 CAN ID when known) ---
        public static final int pigeonCanId = -1;
        public static final boolean gyroReversed = false;
    }

    public static final class VisionConstants {
        public static final String photonCameraName = "photonvision";
        public static final String limelightTableName = "limelight";

        public static final int driverStreamWidth = 320;
        public static final int driverStreamHeight = 240;
        public static final int driverStreamFps = 15;

        public static final String photonDriverStreamUrl = "http://photonvision.local:1181/stream.mjpg";
    }
}
