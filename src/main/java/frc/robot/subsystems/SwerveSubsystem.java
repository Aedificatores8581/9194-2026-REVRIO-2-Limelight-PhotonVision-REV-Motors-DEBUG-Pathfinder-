package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SwerveConstants;

public class SwerveSubsystem extends SubsystemBase {
    private final Pigeon2 gyro;
    private final double simOrFallbackHeadingDeg = 0.0;

    private final Field2d field2d = new Field2d();

    private final SwerveModule[] modules = new SwerveModule[4];

    private final SwerveModulePosition[] modulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
    };

    private SwerveModuleState[] measuredStates = new SwerveModuleState[] {
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState()
    };

    private final SwerveDrivePoseEstimator poseEstimator;

    public SwerveSubsystem() {
        for (int i = 0; i < modules.length; i++) {
            modules[i] = new SwerveModule(SwerveConstants.moduleSpecs[i]);
        }

        gyro = SwerveConstants.pigeonCanId >= 0 ? new Pigeon2(SwerveConstants.pigeonCanId) : null;
        if (gyro != null) {
            gyro.setYaw(0.0);
        }

        poseEstimator = new SwerveDrivePoseEstimator(
            SwerveConstants.swerveKinematics,
            getHeading(),
            getModulePositions(),
            new Pose2d()
        );

        SmartDashboard.putData("Field", field2d);
        field2d.setRobotPose(getPose());

        try {
            RobotConfig config = loadRobotConfig();

            AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getCurrentSpeeds,
                this::drive,
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0),
                    new PIDConstants(5.0, 0.0, 0.0)
                ),
                config,
                () -> {
                    var alliance = DriverStation.getAlliance();
                    return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
                },
                this
            );
        } catch (Exception e) {
            DriverStation.reportError(
                "Failed to load PathPlanner config and configure AutoBuilder: " + e.getMessage(),
                e.getStackTrace()
            );
        }
    }

    private DCMotor getGearedDriveMotor() {
        DCMotor baseMotor = switch (SwerveConstants.driveMotorType) {
            case SPARK_FLEX -> DCMotor.getNeoVortex(1);
            case TALON_FX -> DCMotor.getKrakenX60(1);
            case SPARK_MAX, NONE -> DCMotor.getNEO(1);
        };
        return baseMotor.withReduction(SwerveConstants.driveGearRatio);
    }

    private RobotConfig buildRobotConfigFromConstants() {
        ModuleConfig moduleConfig = new ModuleConfig(
            SwerveConstants.wheelRadiusMeters,
            SwerveConstants.maxSpeedMetersPerSecond,
            SwerveConstants.wheelCoefficientOfFriction,
            getGearedDriveMotor(),
            (double) SwerveConstants.driveCurrentLimit,
            1
        );

        return new RobotConfig(
            SwerveConstants.robotMassKg,
            SwerveConstants.robotMoiKgMetersSq,
            moduleConfig,
            SwerveConstants.flModuleOffset,
            SwerveConstants.frModuleOffset,
            SwerveConstants.blModuleOffset,
            SwerveConstants.brModuleOffset
        );
    }

    private RobotConfig loadRobotConfig() {
        try {
            return buildRobotConfigFromConstants();
        } catch (Exception constantsError) {
            DriverStation.reportWarning(
                "Using PathPlanner GUI settings fallback: " + constantsError.getMessage(),
                false
            );
            try {
                return RobotConfig.fromGUISettings();
            } catch (Exception guiError) {
                throw new IllegalStateException(
                    "Unable to build RobotConfig from Constants or GUI settings",
                    guiError
                );
            }
        }
    }

    public void drive(ChassisSpeeds speeds) {
        SwerveModuleState[] states = SwerveConstants.swerveKinematics.toSwerveModuleStates(speeds);
        setModuleStates(states);
    }

    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.maxSpeedMetersPerSecond);

        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(desiredStates[i]);
            measuredStates[i] = modules[i].getState();
            modulePositions[i] = modules[i].getPosition();
        }
    }

    public void addVisionMeasurement(Pose2d visionPose, double latencyMs) {
        double timestampSeconds = Timer.getFPGATimestamp() - (latencyMs / 1000.0);
        poseEstimator.addVisionMeasurement(visionPose, timestampSeconds);
    }

    public void setVisionPoseOnField(Pose2d visionPose) {
        field2d.getObject("LimelightPose").setPose(visionPose);
    }

    public SwerveModulePosition[] getModulePositions() {
        return modulePositions;
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d pose) {
        poseEstimator.resetPosition(getHeading(), getModulePositions(), pose);
        field2d.setRobotPose(getPose());
    }

    public ChassisSpeeds getCurrentSpeeds() {
        return SwerveConstants.swerveKinematics.toChassisSpeeds(measuredStates);
    }

    public Rotation2d getHeading() {
        if (gyro == null) {
            return Rotation2d.fromDegrees(simOrFallbackHeadingDeg);
        }
        double yaw = gyro.getYaw().getValueAsDouble();
        double adjustedYaw = SwerveConstants.gyroReversed ? -yaw : yaw;
        return Rotation2d.fromDegrees(adjustedYaw);
    }

    public Command getPathfindingCommand(Pose2d targetPose) {
        PathConstraints constraints = new PathConstraints(
            4.0,
            4.0,
            Units.degreesToRadians(540),
            Units.degreesToRadians(720)
        );
        return AutoBuilder.pathfindToPose(targetPose, constraints);
    }

    @Override
    public void periodic() {
        for (int i = 0; i < modules.length; i++) {
            modulePositions[i] = modules[i].getPosition();
            measuredStates[i] = modules[i].getState();
        }

        poseEstimator.update(getHeading(), getModulePositions());
        field2d.setRobotPose(getPose());

        SmartDashboard.putBoolean("Debug/Gyro Connected", gyro != null);
        SmartDashboard.putNumber("Debug/Battery Voltage", RobotController.getBatteryVoltage());
        SmartDashboard.putNumber("Debug/Heading (Deg)", getHeading().getDegrees());
        SmartDashboard.putNumber("Debug/Pose X", getPose().getX());
        SmartDashboard.putNumber("Debug/Pose Y", getPose().getY());
    }
}
