package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.Degrees;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Angle;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.vision.Vision;

/**
 * The team's drivetrain: Tuner X's generated {@link CommandSwerveDrivetrain} plus 9584's overrides,
 * diagnostics and logging. Simulation is CTRE's own swerve model, run by the generated class;
 * maple-sim is switched off until it supports WPILib 2027 (docs/porting-2027.md).
 *
 * <p>{@code generated/TunerConstants.java} and {@code subsystems/CommandSwerveDrivetrain.java} are
 * Tuner X output and are never edited. Each season, generate a new project in Tuner X, copy those
 * two files (and {@code SwerveTelemetry.java}) over the old ones, and read the diff to see what CTRE
 * changed. Everything the team adds lives here, so nothing is lost when they are replaced.
 *
 * <p>Things the generated class already does, so they are not repeated here: alliance operator
 * perspective, device alerts and SysId routines.
 *
 * <p>Vision timestamps are passed to Phoenix unconverted: on Systemcore, NetworkTables, WPILib's
 * Timer and Phoenix all use the same monotonic clock. (2026 had to convert from the FPGA clock.)
 *
 * <p>Logged signals (all under /RealOutputs/Drive/) are listed in docs/logging.md and explained for
 * students in docs/drivetrain-log-guide.md.
 */
public class Drivetrain extends CommandSwerveDrivetrain implements Vision.PoseEstimator {
    /**
     * Where the simulated robot starts: open floor on the blue side, facing red, and the start of
     * the "Example Forward 1m" path.
     */
    private static final Pose2d kSimStartPose = new Pose2d(2.0, 2.5, Rotation2d.ZERO);
    private static final double kBumpTiltThresholdDegrees = 5.0;
    private static final double kOdometryUpdateFrequencyHz = 100.0;
    private static final double kTelemetryUpdateFrequencyHz = 20.0;

    private final SwerveRequest.SwerveDriveBrake lockWheelsRequest = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

    private final StatusSignal<Angle> pitchSignal;
    private final StatusSignal<Angle> rollSignal;
    /** Per-module currents, temperatures, encoder health, and faults. See docs/drivetrain-log-guide.md. */
    private final SwerveModuleDiagnostics moduleDiagnostics;
    /** Team settings layered over the generated TunerConstants, plus a check that they reached the motors. */
    private final SwerveConfigOverrides configOverrides;

    /**
     * Wheels + gyro only, never corrected by vision. Logged as Drive/OdometryPose next to the fused
     * Drive/Pose, so the log can separate "odometry drifted" from "vision moved the pose".
     */
    private final SwerveDriveOdometry rawOdometry;

    /**
     * How far the odometry may have drifted (pushing, skidding) since vision last corrected it.
     * Feeds the pose estimator's state std devs and the vision filter's recovery rule.
     */
    private final OdometryTrust odometryTrust;
    /** Heading state std dev handed to the estimator; vision never corrects heading anyway. */
    private static final double kHeadingStateStdDev = 0.1;
    /** Re-send state std devs only when they changed by more than this, to keep CAN-loop locking rare. */
    private static final double kStateStdDevResendMeters = 0.01;
    private double lastTrustUpdateSec = Double.NaN;
    private double appliedStateStdDev = Double.NaN;

    /** Counts pose and heading resets; see {@link #headingResetCount()}. */
    private int headingResetCount = 0;

    public Drivetrain(SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, kOdometryUpdateFrequencyHz,
            SwerveConfigOverrides.apply(modules));

        pitchSignal = getPigeon2().getPitch();
        rollSignal = getPigeon2().getRoll();
        moduleDiagnostics = new SwerveModuleDiagnostics(getModules());
        configOverrides = new SwerveConfigOverrides(getModules());

        BaseStatusSignal.setUpdateFrequencyForAll(kTelemetryUpdateFrequencyHz, pitchSignal, rollSignal);
        BaseStatusSignal.refreshAll(pitchSignal, rollSignal);

        SwerveDriveState state = getState();
        rawOdometry = new SwerveDriveOdometry(getKinematics(), state.RawHeading, state.ModulePositions, state.Pose);
        odometryTrust = new OdometryTrust(
            OdometryTrust.Config.defaults(SwerveConfigOverrides.kDriveSlipCurrentAmps), getModuleLocations());

        if (Utils.isSimulation()) {
            resetPose(kSimStartPose);
        }
    }

    public Command lockWheelsCommand() {
        return run(() -> setControl(lockWheelsRequest));
    }

    public void requestIdle() {
        setControl(idleRequest);
    }

    /**
     * Goes up by one every time the pose or heading is reset (auto start, the driver's re-zero
     * button). A command that holds a heading compares this between loops and drops its target when
     * it changes, because the old target is relative to a heading that no longer exists.
     */
    public int headingResetCount() {
        return headingResetCount;
    }

    // ---- Vision.PoseEstimator (addVisionMeasurement is the generated class's) ----

    @Override
    public Pose2d pose() {
        return getState().Pose;
    }

    /**
     * Wheels and gyro only, no vision. In simulation this is the robot's true position, because
     * CTRE's model has no wheel slip.
     */
    public Pose2d odometryPose() {
        return rawOdometry.getPose();
    }

    @Override
    public double yawRateRadPerSec() {
        return getState().Velocity.omega;
    }

    @Override
    public double odometryUncertaintyMeters() {
        return odometryTrust.uncertaintyMeters();
    }

    /** Also tells OdometryTrust that a correction landed. */
    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs) {
        double residual = visionRobotPoseMeters.getTranslation().getDistance(getState().Pose.getTranslation());
        super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
        odometryTrust.onVisionAccepted(residual, visionMeasurementStdDevs.get(0, 0));
    }

    public OdometryTrust odometryTrust() {
        return odometryTrust;
    }

    // ---- periodic + logging ----

    @Override
    public void periodic() {
        super.periodic(); // operator perspective

        SwerveDriveState state = getState();
        Pose2d odometryPose = rawOdometry.update(state.RawHeading, state.ModulePositions);

        Logger.recordOutput("Drive/Pose", state.Pose);
        Logger.recordOutput("Drive/OdometryPose", odometryPose);
        Logger.recordOutput("Drive/VisionCorrectionMeters",
            state.Pose.getTranslation().getDistance(odometryPose.getTranslation()));
        Logger.recordOutput("Drive/GyroYawDegrees", state.RawHeading.getDegrees());
        Logger.recordOutput("Drive/OdometryFrequencyHz", 1.0 / state.OdometryPeriod);

        Logger.recordOutput("Drive/Pose3d", getPose3d());
        Logger.recordOutput("Drive/X", state.Pose.getX());
        Logger.recordOutput("Drive/Y", state.Pose.getY());
        Logger.recordOutput("Drive/Rotation3d", getRobotRotation3d());
        Logger.recordOutput("Drive/PitchDegrees", getPitchDegrees());
        Logger.recordOutput("Drive/RollDegrees", getRollDegrees());
        Logger.recordOutput("Drive/TiltMagnitudeDegrees", getTiltMagnitudeDegrees());
        Logger.recordOutput("Drive/OnBump", isRobotOnBump());

        moduleDiagnostics.logPeriodic();
        updateOdometryTrust(state);
        if (RobotState.isDisabled()) {
            // Reads configs back over CAN, so only while disabled to avoid blocking the drive loop.
            configOverrides.verifyPeriodic();
        }

        Logger.recordOutput("BatteryVoltage", RobotController.getBatteryVoltage());
        Logger.recordOutput("Drive/TargetStates", state.ModuleTargets);
        Logger.recordOutput("Drive/MeasuredStates", state.ModuleVelocities);
        Logger.recordOutput("Drive/MeasuredSpeeds", state.Velocity);
    }

    /**
     * Feeds this loop's module measurements to {@link OdometryTrust} and hands the estimator the
     * resulting state std devs, so an accepted vision estimate after a long push moves the pose
     * nearly all the way instead of the usual fraction. Logged under Drive/Trust/.
     */
    private void updateOdometryTrust(SwerveDriveState state) {
        double now = Timer.getTimestamp();
        double dt = Double.isNaN(lastTrustUpdateSec) ? 0.02 : now - lastTrustUpdateSec;
        lastTrustUpdateSec = now;
        odometryTrust.update(dt, state.ModuleVelocities, state.Velocity.omega,
            moduleDiagnostics.driveStatorCurrentsAmps());

        double sd = odometryTrust.stateStdDevMeters();
        if (Double.isNaN(appliedStateStdDev) || Math.abs(sd - appliedStateStdDev) > kStateStdDevResendMeters) {
            setStateStdDevs(VecBuilder.fill(sd, sd, kHeadingStateStdDev));
            appliedStateStdDev = sd;
        }
        Logger.recordOutput("Drive/Trust/UncertaintyMeters", odometryTrust.uncertaintyMeters());
        Logger.recordOutput("Drive/Trust/StateStdDevMeters", sd);
        Logger.recordOutput("Drive/Trust/Pushing", odometryTrust.pushing());
        Logger.recordOutput("Drive/Trust/Skidding", odometryTrust.skidding());
        Logger.recordOutput("Drive/Trust/SkidMetersPerSec", odometryTrust.skidMetersPerSec());
    }

    /** Snapshot of sticky faults, logged once on disable so a fault that cleared is still recorded. */
    public void logStickyFaults() {
        for (var module : getModules()) {
            int driveId = module.getDriveMotor().getDeviceID();
            int steerId = module.getSteerMotor().getDeviceID();
            Logger.recordOutput("Drive/Faults/Drive" + driveId, module.getDriveMotor().getStickyFaultField().getValueAsDouble());
            Logger.recordOutput("Drive/Faults/Steer" + steerId, module.getSteerMotor().getStickyFaultField().getValueAsDouble());
        }
    }

    public double getPitchDegrees() {
        return pitchSignal.getValue().in(Degrees);
    }

    public double getRollDegrees() {
        return rollSignal.getValue().in(Degrees);
    }

    public double getTiltMagnitudeDegrees() {
        return Math.hypot(getPitchDegrees(), getRollDegrees());
    }

    public boolean isRobotOnBump() {
        return getTiltMagnitudeDegrees() >= kBumpTiltThresholdDegrees;
    }

    public Rotation3d getRobotRotation3d() {
        Rotation3d pigeonRotation = getPigeon2().getRotation3d();
        double yawRadians = getState().Pose.getRotation().getRadians();
        return new Rotation3d(pigeonRotation.getX(), pigeonRotation.getY(), yawRadians);
    }

    public Pose3d getPose3d() {
        Pose2d pose2d = getState().Pose;
        return new Pose3d(pose2d.getX(), pose2d.getY(), 0.0, getRobotRotation3d());
    }

    // ---- resets: all of them bump headingResetCount ----

    @Override
    public void resetPose(Pose2d pose) {
        super.resetPose(pose);
        SwerveDriveState state = getState();
        rawOdometry.resetPosition(state.RawHeading, state.ModulePositions, pose);
        odometryTrust.reset();
        headingResetCount++;
    }

    @Override
    public void resetRotation(Rotation2d rotation) {
        super.resetRotation(rotation);
        headingResetCount++;
    }

    @Override
    public void seedFieldCentric() {
        super.seedFieldCentric();
        headingResetCount++;
    }

    @Override
    public void seedFieldCentric(Rotation2d rotation) {
        super.seedFieldCentric(rotation);
        headingResetCount++;
    }
}
