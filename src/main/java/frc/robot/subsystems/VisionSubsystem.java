package frc.robot.subsystems;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

public class VisionSubsystem extends SubsystemBase {
    private final NetworkTable limelightTable;
    private final PhotonCamera photonCamera;
    private final HttpCamera driverStream;

    private PhotonPipelineResult latestPhotonResult = new PhotonPipelineResult();

    public record LimelightPoseMeasurement(Pose2d pose, double latencyMs, double tagArea) {}

    public VisionSubsystem() {
        limelightTable = NetworkTableInstance.getDefault().getTable(VisionConstants.limelightTableName);
        photonCamera = new PhotonCamera(VisionConstants.photonCameraName);

        driverStream = new HttpCamera(
            VisionConstants.photonCameraName + "-driver",
            VisionConstants.photonDriverStreamUrl
        );
        CameraServer.addCamera(driverStream);

        SmartDashboard.putNumber("Config/Driver Stream Width", VisionConstants.driverStreamWidth);
        SmartDashboard.putNumber("Config/Driver Stream Height", VisionConstants.driverStreamHeight);
        SmartDashboard.putNumber("Config/Driver Stream FPS", VisionConstants.driverStreamFps);
    }

    public boolean limelightHasTarget() {
        return limelightTable.getEntry("tv").getDouble(0.0) == 1.0;
    }

    public double getLimelightTx() {
        return limelightTable.getEntry("tx").getDouble(0.0);
    }

    public double getLimelightTy() {
        return limelightTable.getEntry("ty").getDouble(0.0);
    }

    public double getLimelightTa() {
        return limelightTable.getEntry("ta").getDouble(0.0);
    }

    public double[] getLimelightBotPoseBlue() {
        return limelightTable.getEntry("botpose_wpiblue").getDoubleArray(new double[0]);
    }

    public Optional<LimelightPoseMeasurement> getLimelightVisionMeasurement() {
        if (!limelightHasTarget()) {
            return Optional.empty();
        }

        double[] botPose = getLimelightBotPoseBlue();
        if (botPose.length < 7) {
            return Optional.empty();
        }

        double x = botPose[0];
        double y = botPose[1];
        double yawDeg = botPose[5];
        double latencyMs = botPose[6];
        double ta = getLimelightTa();

        // Reject unset (0, 0) poses or coordinates outside typical FRC field bounds
        boolean nearOrigin = Math.hypot(x, y) < 0.05;
        boolean inBounds = x >= -0.5 && x <= 17.5 && y >= -0.5 && y <= 9.0;
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yawDeg)
                || nearOrigin || !inBounds) {
            return Optional.empty();
        }

        return Optional.of(
            new LimelightPoseMeasurement(
                new Pose2d(x, y, Rotation2d.fromDegrees(yawDeg)),
                latencyMs,
                ta
            )
        );
    }

    public boolean hasValidLimelightPose() {
        return getLimelightVisionMeasurement().isPresent();
    }

    public Pose2d getLimelightPose2d() {
        return getLimelightVisionMeasurement()
            .map(LimelightPoseMeasurement::pose)
            .orElseGet(Pose2d::new);
    }

    public double getLimelightLatencyMs() {
        return getLimelightVisionMeasurement()
            .map(LimelightPoseMeasurement::latencyMs)
            .orElse(0.0);
    }

    public PhotonPipelineResult getPhotonResult() {
        return latestPhotonResult;
    }

    public boolean photonHasTargets() {
        return latestPhotonResult.hasTargets();
    }

    public int getBestAprilTagId() {
        if (latestPhotonResult.hasTargets()) {
            return latestPhotonResult.getBestTarget().getFiducialId();
        }
        return -1;
    }

    @Override
    public void periodic() {
        var unreadResults = photonCamera.getAllUnreadResults();
        if (!unreadResults.isEmpty()) {
            latestPhotonResult = unreadResults.get(unreadResults.size() - 1);
        }

        boolean photonTarget = photonHasTargets();
        int bestTagId = getBestAprilTagId();
        boolean limelightTarget = limelightHasTarget();
        double limelightTx = getLimelightTx();

        SmartDashboard.putBoolean("Debug/Photon Has Targets", photonTarget);
        SmartDashboard.putNumber("Debug/Best AprilTag ID", bestTagId);
        SmartDashboard.putBoolean("Debug/Limelight Has Target", limelightTarget);
        SmartDashboard.putNumber("Debug/Limelight Tx", limelightTx);
        SmartDashboard.putBoolean("Debug/Limelight Valid Pose", hasValidLimelightPose());
    }
}
