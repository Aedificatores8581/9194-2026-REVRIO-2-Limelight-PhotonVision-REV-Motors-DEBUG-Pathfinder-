package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.ModuleConfigSpec;
import frc.robot.Constants.SwerveConstants;

class SwerveModule {
    private final ModuleConfigSpec spec;

    private SparkMax driveSparkMax;
    private SparkMax steerSparkMax;
    private SparkFlex driveSparkFlex;
    private SparkFlex steerSparkFlex;
    private TalonFX driveTalonFx;
    private TalonFX steerTalonFx;

    private final VelocityVoltage talonVelocityRequest = new VelocityVoltage(0).withSlot(0);
    private final PositionVoltage talonPositionRequest = new PositionVoltage(0).withSlot(0);

    private Rotation2d currentAngle = new Rotation2d();
    private double currentDistanceMeters = 0.0;
    private double currentSpeedMps = 0.0;

    SwerveModule(ModuleConfigSpec spec) {
        this.spec = spec;
        configureDriveMotor();
        configureSteerMotor();
    }

    private void configureDriveMotor() {
        if (spec.driveCanId() < 0) {
            return;
        }
        switch (SwerveConstants.driveMotorType) {
            case SPARK_MAX -> {
                driveSparkMax = new SparkMax(spec.driveCanId(), MotorType.kBrushless);
                SparkMaxConfig cfg = new SparkMaxConfig();
                cfg.inverted(SwerveConstants.driveMotorsInverted);
                cfg.smartCurrentLimit(SwerveConstants.driveCurrentLimit);
                cfg.closedLoop.pid(
                    SwerveConstants.driveKP,
                    SwerveConstants.driveKI,
                    SwerveConstants.driveKD,
                    ClosedLoopSlot.kSlot0
                );
                driveSparkMax.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            }
            case SPARK_FLEX -> {
                driveSparkFlex = new SparkFlex(spec.driveCanId(), MotorType.kBrushless);
                SparkFlexConfig cfg = new SparkFlexConfig();
                cfg.inverted(SwerveConstants.driveMotorsInverted);
                cfg.smartCurrentLimit(SwerveConstants.driveCurrentLimit);
                cfg.closedLoop.pid(
                    SwerveConstants.driveKP,
                    SwerveConstants.driveKI,
                    SwerveConstants.driveKD,
                    ClosedLoopSlot.kSlot0
                );
                driveSparkFlex.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            }
            case TALON_FX -> {
                driveTalonFx = new TalonFX(spec.driveCanId());
                TalonFXConfiguration cfg = new TalonFXConfiguration();
                cfg.MotorOutput.Inverted = SwerveConstants.driveMotorsInverted
                    ? InvertedValue.Clockwise_Positive
                    : InvertedValue.CounterClockwise_Positive;
                cfg.CurrentLimits.SupplyCurrentLimit = SwerveConstants.driveCurrentLimit;
                cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
                cfg.Slot0.kP = SwerveConstants.driveKP;
                cfg.Slot0.kI = SwerveConstants.driveKI;
                cfg.Slot0.kD = SwerveConstants.driveKD;
                driveTalonFx.getConfigurator().apply(cfg);
            }
            case NONE -> {}
        }
    }

    private void configureSteerMotor() {
        if (spec.steerCanId() < 0) {
            return;
        }
        switch (SwerveConstants.steerMotorType) {
            case SPARK_MAX -> {
                steerSparkMax = new SparkMax(spec.steerCanId(), MotorType.kBrushless);
                SparkMaxConfig cfg = new SparkMaxConfig();
                cfg.inverted(SwerveConstants.steerMotorsInverted);
                cfg.smartCurrentLimit(SwerveConstants.steerCurrentLimit);
                cfg.closedLoop.pid(
                    SwerveConstants.steerKP,
                    SwerveConstants.steerKI,
                    SwerveConstants.steerKD,
                    ClosedLoopSlot.kSlot0
                );
                steerSparkMax.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            }
            case SPARK_FLEX -> {
                steerSparkFlex = new SparkFlex(spec.steerCanId(), MotorType.kBrushless);
                SparkFlexConfig cfg = new SparkFlexConfig();
                cfg.inverted(SwerveConstants.steerMotorsInverted);
                cfg.smartCurrentLimit(SwerveConstants.steerCurrentLimit);
                cfg.closedLoop.pid(
                    SwerveConstants.steerKP,
                    SwerveConstants.steerKI,
                    SwerveConstants.steerKD,
                    ClosedLoopSlot.kSlot0
                );
                steerSparkFlex.configure(cfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            }
            case TALON_FX -> {
                steerTalonFx = new TalonFX(spec.steerCanId());
                TalonFXConfiguration cfg = new TalonFXConfiguration();
                cfg.MotorOutput.Inverted = SwerveConstants.steerMotorsInverted
                    ? InvertedValue.Clockwise_Positive
                    : InvertedValue.CounterClockwise_Positive;
                cfg.CurrentLimits.SupplyCurrentLimit = SwerveConstants.steerCurrentLimit;
                cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
                cfg.Slot0.kP = SwerveConstants.steerKP;
                cfg.Slot0.kI = SwerveConstants.steerKI;
                cfg.Slot0.kD = SwerveConstants.steerKD;
                steerTalonFx.getConfigurator().apply(cfg);
            }
            case NONE -> {}
        }
    }

    void setDesiredState(SwerveModuleState desiredState) {
        SwerveModuleState state = new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
        state.optimize(currentAngle);

        double wheelRps = state.speedMetersPerSecond / SwerveConstants.wheelCircumferenceMeters;
        double motorRps = wheelRps * SwerveConstants.driveGearRatio;
        double targetSteerRotations =
            state.angle.getRotations() * SwerveConstants.steerGearRatio
            + spec.steerZeroOffsetRotations();

        applyDriveOutput(state.speedMetersPerSecond, motorRps);
        applySteerOutput(state.angle, targetSteerRotations);

        currentAngle = state.angle;
        currentSpeedMps = state.speedMetersPerSecond;
        currentDistanceMeters += currentSpeedMps * 0.02;
    }

    private boolean hasDrivePidConfigured() {
        return SwerveConstants.driveKP != 0.0
            || SwerveConstants.driveKI != 0.0
            || SwerveConstants.driveKD != 0.0;
    }

    private void applyDriveOutput(double speedMps, double motorRps) {
        double scaledSpeed = speedMps * SwerveConstants.drivePowerScaling;
        double dutyCycle = SwerveConstants.maxSpeedMetersPerSecond > 0
            ? Math.max(-1.0, Math.min(1.0, scaledSpeed / SwerveConstants.maxSpeedMetersPerSecond))
            : 0.0;
        boolean useVelocityPid = hasDrivePidConfigured();

        if (driveSparkMax != null) {
            if (useVelocityPid) {
                driveSparkMax.getClosedLoopController()
                    .setSetpoint(motorRps * 60.0, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
            } else {
                driveSparkMax.set(dutyCycle);
            }
        } else if (driveSparkFlex != null) {
            if (useVelocityPid) {
                driveSparkFlex.getClosedLoopController()
                    .setSetpoint(motorRps * 60.0, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
            } else {
                driveSparkFlex.set(dutyCycle);
            }
        } else if (driveTalonFx != null) {
            if (useVelocityPid) {
                driveTalonFx.setControl(talonVelocityRequest.withVelocity(motorRps));
            } else {
                driveTalonFx.set(dutyCycle);
            }
        }
    }

    private void applySteerOutput(Rotation2d angle, double targetSteerRotations) {
        if (steerSparkMax != null) {
            steerSparkMax.getClosedLoopController().setSetpoint(
                targetSteerRotations,
                ControlType.kPosition,
                ClosedLoopSlot.kSlot0
            );
        } else if (steerSparkFlex != null) {
            steerSparkFlex.getClosedLoopController().setSetpoint(
                targetSteerRotations,
                ControlType.kPosition,
                ClosedLoopSlot.kSlot0
            );
        } else if (steerTalonFx != null) {
            steerTalonFx.setControl(talonPositionRequest.withPosition(targetSteerRotations));
        } else {
            currentAngle = angle;
        }
    }

    SwerveModuleState getState() {
        return new SwerveModuleState(currentSpeedMps, currentAngle);
    }

    SwerveModulePosition getPosition() {
        return new SwerveModulePosition(currentDistanceMeters, currentAngle);
    }
}
