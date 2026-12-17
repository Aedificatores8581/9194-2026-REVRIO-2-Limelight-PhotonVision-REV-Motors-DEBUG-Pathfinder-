package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.SwerveSubsystem;
import java.util.function.DoubleSupplier;

public class TeleopDrive extends Command {
    private final SwerveSubsystem swerveSubsystem;
    private final DoubleSupplier xSpdFunction, ySpdFunction, rotSpdFunction;
    private final boolean fieldRelative;

    public TeleopDrive(SwerveSubsystem swerveSubsystem,
                       DoubleSupplier xSpdFunction,
                       DoubleSupplier ySpdFunction,
                       DoubleSupplier rotSpdFunction,
                       boolean fieldRelative) {
        this.swerveSubsystem = swerveSubsystem;
        this.xSpdFunction = xSpdFunction;
        this.ySpdFunction = ySpdFunction;
        this.rotSpdFunction = rotSpdFunction;
        this.fieldRelative = fieldRelative;

        addRequirements(swerveSubsystem);
    }

    private static double applyScaledDeadband(double value, double deadband) {
        double abs = Math.abs(value);
        if (abs <= deadband) {
            return 0.0;
        }
        double scaled = (abs - deadband) / (1.0 - deadband);
        return Math.copySign(Math.max(0.0, Math.min(1.0, scaled)), value);
    }

    @Override
    public void execute() {
        double deadband = OperatorConstants.driveDeadband;

        double xSpeed = applyScaledDeadband(xSpdFunction.getAsDouble(), deadband)
            * SwerveConstants.maxSpeedMetersPerSecond
            * SwerveConstants.drivePowerScaling;
        double ySpeed = applyScaledDeadband(ySpdFunction.getAsDouble(), deadband)
            * SwerveConstants.maxSpeedMetersPerSecond
            * SwerveConstants.drivePowerScaling;
        double rotSpeed = applyScaledDeadband(rotSpdFunction.getAsDouble(), deadband)
            * SwerveConstants.maxAngularSpeedRadiansPerSecond;

        ChassisSpeeds speeds = fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rotSpeed, swerveSubsystem.getHeading())
            : new ChassisSpeeds(xSpeed, ySpeed, rotSpeed);

        swerveSubsystem.drive(speeds);
    }

    @Override
    public void end(boolean interrupted) {
        swerveSubsystem.drive(new ChassisSpeeds(0.0, 0.0, 0.0));
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
