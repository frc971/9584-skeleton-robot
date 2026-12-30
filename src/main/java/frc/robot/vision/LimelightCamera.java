package frc.robot.vision;

import java.util.Optional;

import com.limelightvision.FiducialTarget;
import com.limelightvision.IMUMode;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * A Limelight 4 used for AprilTag localization, read through Limelight's own library
 * (vendordeps/LimelightLib-alpha7.json).
 *
 * <p>Everything about how the camera is mounted is set FROM CODE at startup, so the mounting lives
 * in git instead of in each camera's web UI, and swapping a camera body needs no web-UI setup beyond
 * its name and pipeline. The exception is an all-zero mounting: Limelight takes that to mean "no
 * override" and uses the web UI's.
 *
 * <p>The library can reject estimates itself. Its verdict is only used for frames that are broken
 * or old ({@link #kUnusable}); deciding which good frames to trust is {@link VisionFilter}'s job, so
 * that every rejection is logged with a reason.
 */
public class LimelightCamera implements VisionCamera {
    /** A camera that has not sent a frame for this long is treated as disconnected. */
    private static final double kStaleFrameSeconds = 0.5;
    /** Longest Rewind capture the camera accepts. */
    public static final double kMaxRewindSeconds = 165.0;

    /** Library rejections that mean there is no real estimate in the frame. */
    private static final int kUnusable = PoseEstimateConfig.REJECT_DECODE_ERROR
        | PoseEstimateConfig.REJECT_NONFINITE
        | PoseEstimateConfig.REJECT_NO_TIMESTAMP
        | PoseEstimateConfig.REJECT_MISSING_POSE
        | PoseEstimateConfig.REJECT_STALE;

    private final Limelight camera;

    /**
     * @param name           the camera's hostname/NT name, e.g. "limelight-front"
     * @param robotToCamera  camera position relative to robot center, from CAD:
     *                       x forward, y left, z up (meters); roll/pitch/yaw (radians)
     * @param pipeline       AprilTag localization pipeline index
     */
    public LimelightCamera(String name, Transform3d robotToCamera, int pipeline) {
        camera = new Limelight(name).withStaleFrameThreshold(kStaleFrameSeconds);
        camera.setPipelineIndex(pipeline);
        // Same axes as robotToCamera. (Before 2027, Limelight's y was positive to the RIGHT.)
        camera.setCameraPoseRobotSpaceOverride(
            new Pose3d(robotToCamera.getTranslation(), robotToCamera.getRotation()));
        // Use the robot's gyro (sent every loop) for MegaTag2. The LL4's internal IMU modes are
        // worth an experiment but are not the default until measured.
        camera.setIMUMode(IMUMode.EXTERNAL);
        camera.setRewindEnabled(true);
    }

    @Override
    public String name() {
        return camera.getName();
    }

    @Override
    public void setRobotOrientation(double yawDegrees, double yawRateDegreesPerSec) {
        camera.setRobotOrientation(yawDegrees, yawRateDegreesPerSec, 0, 0, 0, 0);
    }

    @Override
    public Optional<VisionMeasurement> megaTag2() {
        return toMeasurement(camera.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE));
    }

    @Override
    public Optional<VisionMeasurement> megaTag1() {
        return toMeasurement(camera.getPoseEstimate(PoseEstimateType.MT1_WPIBLUE));
    }

    private Optional<VisionMeasurement> toMeasurement(PoseEstimate estimate) {
        if (estimate.fieldedTagCount == 0 || (estimate.rejectionFlags & kUnusable) != 0) {
            return Optional.empty();
        }
        double maxAmbiguity = 0.0;
        for (FiducialTarget tag : estimate.getFieldedFiducials()) {
            maxAmbiguity = Math.max(maxAmbiguity, tag.ambiguity);
        }
        return Optional.of(new VisionMeasurement(
            name(),
            estimate.pose,
            estimate.timestampSeconds,
            estimate.fieldedTagCount,
            estimate.avgTagDistanceMeters,
            maxAmbiguity,
            estimate.latencyMillis,
            estimate.isMT2()));
    }

    @Override
    public CameraHealth health() {
        if (!camera.isConnected()) {
            return CameraHealth.disconnected();
        }
        LimelightResults results = camera.getLatestResults();
        return new CameraHealth(
            true,
            results.hardware.fps,
            results.hardware.cpuTempCelsius,
            results.hardware.cpuUsagePercent,
            results.hardware.ramUsagePercent,
            results.pipelineIndex);
    }

    @Override
    public void saveRewind(double seconds) {
        camera.triggerRewindCapture(Math.min(seconds, kMaxRewindSeconds));
    }

    @Override
    public void saveSnapshot() {
        camera.triggerSnapshot();
    }
}
