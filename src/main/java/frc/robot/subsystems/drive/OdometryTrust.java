package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * How far the wheel odometry may have drifted since vision last corrected it, in meters.
 *
 * <p>Wheel odometry is only right while the wheels grip. 2026 mttd q68: 35 s of pushing other
 * robots with the drive motors at their 70 A slip limit and no AprilTag in view carried the pose
 * 14 m past the end of the field. Nothing in the robot knew the odometry was wrong, so the next
 * single-tag estimate (18 m away) looked like a bad solve instead of the truth.
 *
 * <p>This class keeps a running estimate of that error. Each loop it adds the distance the wheels
 * said the robot moved when
 * <ul>
 *   <li><b>pushing:</b> a drive motor is at (or near) its slip current: the wheel is at the
 *       traction limit, so its speed says nothing about the robot's; or</li>
 *   <li><b>skidding:</b> the four modules' translational velocities (rotation removed) disagree
 *       by more than a wheel on carpet can, so at least one is slipping;</li>
 * </ul>
 * plus a small fraction of normal driving distance (odometry is never perfect). An accepted vision
 * estimate shrinks it to what the Kalman update leaves behind. A pose reset zeroes it.
 *
 * <p>It is used two ways: as the pose estimator's state standard deviation
 * ({@link #stateStdDevMeters}), so that when odometry is known to be bad the next accepted
 * estimate moves the pose almost all the way instead of a fraction; and by
 * {@code VisionFilter}, which lets a single-tag estimate correct further than its usual cap
 * when the odometry's own uncertainty covers the correction.
 *
 * <p>Pure math, no hardware: see OdometryTrustTest. Not tuned on a real robot yet; the defaults
 * come from the 2026 mttd logs via the analyzer's {@code tools/localization_replay.py}.
 */
public final class OdometryTrust {

    /**
     * @param slipCurrentAmps           the drive stator (slip) limit, SwerveConfigOverrides.kDriveSlipCurrentAmps
     * @param pushingCurrentFraction    a drive motor at this fraction of the slip current or more is
     *                                  treated as at the traction limit (q68 pushing: 60+ A of 70)
     * @param pushingWheelCount         this many wheels at the limit in one loop counts as pushing
     * @param skidThresholdMetersPerSec modules' translational velocities disagreeing by more than
     *                                  this means one is slipping (mttd logs: a gripping swerve agrees
     *                                  to ~0.2 m/s typical, ~0.6 at the 90th percentile; 0.75 flagged
     *                                  7% of low-current loops, 1.0 about 3%, with identical replay
     *                                  results)
     * @param normalDriftFraction       odometry error per meter driven with full grip
     * @param baseStdDevMeters          pose estimator state std dev with no suspected slip (CTRE's
     *                                  default is 0.1)
     * @param maxStdDevMeters           cap on the state std dev handed to the estimator
     * @param maxUncertaintyMeters      cap on the accumulated error (a field diagonal is ~18 m)
     */
    public record Config(
        double slipCurrentAmps,
        double pushingCurrentFraction,
        int pushingWheelCount,
        double skidThresholdMetersPerSec,
        double normalDriftFraction,
        double baseStdDevMeters,
        double maxStdDevMeters,
        double maxUncertaintyMeters) {

        public static Config defaults(double slipCurrentAmps) {
            return new Config(slipCurrentAmps, 0.85, 1, 1.0, 0.02, 0.1, 5.0, 20.0);
        }
    }

    private final Config config;
    private final Translation2d[] moduleLocations;

    private double uncertaintyMeters = 0.0;
    private boolean pushing = false;
    private boolean skidding = false;
    private double lastLoopDistanceMeters = 0.0;
    private double lastSkidMetersPerSec = 0.0;

    public OdometryTrust(Config config, Translation2d[] moduleLocations) {
        this.config = config;
        this.moduleLocations = moduleLocations.clone();
    }

    public Config config() {
        return config;
    }

    /**
     * Call once per loop with what the modules measured.
     *
     * @param dtSeconds          time since the last call
     * @param measured           each module's measured speed and angle (robot-relative)
     * @param omegaRadPerSec     robot yaw rate, counterclockwise positive
     * @param driveStatorAmps    each module's drive stator current, same order as {@code measured}
     */
    public void update(double dtSeconds, SwerveModuleState[] measured, double omegaRadPerSec,
        double[] driveStatorAmps) {
        int n = Math.min(measured.length, moduleLocations.length);
        if (n == 0 || dtSeconds <= 0) {
            return;
        }

        // Each module's translational velocity: its wheel velocity minus the part rotation adds.
        double[] vx = new double[n];
        double[] vy = new double[n];
        double meanX = 0.0;
        double meanY = 0.0;
        for (int i = 0; i < n; i++) {
            SwerveModuleState s = measured[i];
            double speed = s.speedMetersPerSecond;
            Translation2d r = moduleLocations[i];
            vx[i] = speed * s.angle.getCos() + omegaRadPerSec * r.getY();
            vy[i] = speed * s.angle.getSin() - omegaRadPerSec * r.getX();
            meanX += vx[i] / n;
            meanY += vy[i] / n;
        }
        double maxDeviation = 0.0;
        for (int i = 0; i < n; i++) {
            maxDeviation = Math.max(maxDeviation, Math.hypot(vx[i] - meanX, vy[i] - meanY));
        }
        lastSkidMetersPerSec = maxDeviation;
        skidding = maxDeviation > config.skidThresholdMetersPerSec();

        int atLimit = 0;
        double limit = config.pushingCurrentFraction() * config.slipCurrentAmps();
        for (int i = 0; i < Math.min(n, driveStatorAmps.length); i++) {
            if (Math.abs(driveStatorAmps[i]) >= limit) {
                atLimit++;
            }
        }
        pushing = atLimit >= config.pushingWheelCount();

        lastLoopDistanceMeters = Math.hypot(meanX, meanY) * dtSeconds;
        double suspect = (pushing || skidding)
            ? lastLoopDistanceMeters
            : config.normalDriftFraction() * lastLoopDistanceMeters;
        uncertaintyMeters = Math.min(config.maxUncertaintyMeters(), uncertaintyMeters + suspect);
    }

    /**
     * An estimate was applied. A Kalman update with gain k leaves (1 - k) of the residual behind,
     * plus the estimate's own error.
     *
     * @param residualMeters   how far the estimate was from the pose before the update
     * @param visionStdDevMeters the x/y standard deviation the estimate was applied with
     */
    public void onVisionAccepted(double residualMeters, double visionStdDevMeters) {
        double k = kalmanGain(stateStdDevMeters(), visionStdDevMeters);
        uncertaintyMeters = Math.min(config.maxUncertaintyMeters(),
            visionStdDevMeters + (1.0 - k) * Math.abs(residualMeters));
    }

    /** The pose was set from outside (auto start, driver re-zero): no accumulated error. */
    public void reset() {
        uncertaintyMeters = 0.0;
        pushing = false;
        skidding = false;
    }

    /** Accumulated suspected odometry error since the last reset or accepted estimate, meters. */
    public double uncertaintyMeters() {
        return uncertaintyMeters;
    }

    /** A drive motor was at the traction limit on the last update. */
    public boolean pushing() {
        return pushing;
    }

    /** The modules disagreed about the robot's velocity on the last update. */
    public boolean skidding() {
        return skidding;
    }

    /** Largest module-vs-mean translational velocity difference on the last update, m/s. */
    public double skidMetersPerSec() {
        return lastSkidMetersPerSec;
    }

    /** Distance the wheels said the robot moved on the last update. */
    public double lastLoopDistanceMeters() {
        return lastLoopDistanceMeters;
    }

    /**
     * The x/y state standard deviation to give the pose estimator: the base value when the
     * odometry is trusted, growing with the accumulated error so the next vision estimate is
     * weighted accordingly.
     */
    public double stateStdDevMeters() {
        double sd = Math.hypot(config.baseStdDevMeters(), uncertaintyMeters);
        return Math.min(config.maxStdDevMeters(), sd);
    }

    /**
     * The gain WPILib's (and CTRE's) pose estimator uses for a vision update: q / (q + sqrt(q r))
     * with q and r the state and vision variances. 1 = jump fully to the estimate.
     */
    public static double kalmanGain(double stateStdDevMeters, double visionStdDevMeters) {
        double q = stateStdDevMeters * stateStdDevMeters;
        double r = visionStdDevMeters * visionStdDevMeters;
        if (q == 0.0) {
            return 0.0;
        }
        return q / (q + Math.sqrt(q * r));
    }
}
