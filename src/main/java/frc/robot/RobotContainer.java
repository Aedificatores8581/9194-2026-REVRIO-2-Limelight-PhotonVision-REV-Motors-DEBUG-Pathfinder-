package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.TeleopDrive;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import java.util.Set;

public class RobotContainer {

    // 1. Subsystems and controllers (single roboRIO 2.0 hardware ownership)
    private final SwerveSubsystem swerveSubsystem = new SwerveSubsystem();
    private final VisionSubsystem visionSubsystem = new VisionSubsystem();
    private final CommandXboxController driverController = new CommandXboxController(0);

    private final SendableChooser<Command> autoChooser = new SendableChooser<>();
    private final NetworkTable smartDashboardTable =
        NetworkTableInstance.getDefault().getTable("SmartDashboard");
    private final NetworkTableEntry debugModeEntry = smartDashboardTable.getEntry("DebugMode");

    public RobotContainer() {
        configureDashboardFlags();
        configureAutoChooser();
        configureButtonBindings();
    }

    private void configureDashboardFlags() {
        debugModeEntry.setDefaultBoolean(false);
        SmartDashboard.putBoolean("DebugMode", false);
    }

    public boolean isDebugModeEnabled() {
        return debugModeEntry.getBoolean(false);
    }

    private void configureAutoChooser() {
        autoChooser.setDefaultOption("Do Nothing", Commands.none());
        // Add PathPlanner autos here once exported, e.g.:
        // autoChooser.addOption("Example Auto", new PathPlannerAuto("Example Auto"));
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    private void configureButtonBindings() {
        // Default teleop drive command
        swerveSubsystem.setDefaultCommand(
            new TeleopDrive(
                swerveSubsystem,
                () -> -driverController.getLeftY(),
                () -> -driverController.getLeftX(),
                () -> -driverController.getRightX(),
                true
            )
        );

        // X Button: Pathfinds directly to a hardcoded test coordinate (interruptible)
        driverController.x().onTrue(
            swerveSubsystem.getPathfindingCommand(new Pose2d(2.0, 3.0, new Rotation2d()))
        );

        // Y Button: Pathfinds to coordinates from SmartDashboard / NetworkTables
        driverController.y().onTrue(
            Commands.defer(() -> {
                double x = smartDashboardTable.getEntry("TargetX").getDouble(0.0);
                double y = smartDashboardTable.getEntry("TargetY").getDouble(0.0);
                double rot = smartDashboardTable.getEntry("TargetRot").getDouble(0.0);

                Pose2d dashboardTarget = new Pose2d(x, y, Rotation2d.fromDegrees(rot));
                return swerveSubsystem.getPathfindingCommand(dashboardTarget);
            }, Set.of(swerveSubsystem))
        );

        // NetworkTables trigger for remote/dashboard pathfinding
        NetworkTableEntry navigateEntry = smartDashboardTable.getEntry("NavigateTrigger");
        navigateEntry.setDefaultBoolean(false);

        new Trigger(() -> navigateEntry.getBoolean(false))
            .onTrue(
                Commands.defer(() -> {
                    double x = smartDashboardTable.getEntry("TargetX").getDouble(0.0);
                    double y = smartDashboardTable.getEntry("TargetY").getDouble(0.0);
                    double rot = smartDashboardTable.getEntry("TargetRot").getDouble(0.0);

                    navigateEntry.setBoolean(false);
                    return swerveSubsystem.getPathfindingCommand(
                        new Pose2d(x, y, Rotation2d.fromDegrees(rot))
                    );
                }, Set.of(swerveSubsystem))
            );
    }

    public void periodic() {
        visionSubsystem.getLimelightVisionMeasurement().ifPresent(measurement -> {
            swerveSubsystem.addVisionMeasurement(measurement.pose(), measurement.latencyMs());
            swerveSubsystem.setVisionPoseOnField(measurement.pose());
        });
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
