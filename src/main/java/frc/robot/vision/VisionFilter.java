package frc.robot.vision;

import java.util.ArrayDeque;
import java.util.Iterator;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Decides whether one vision estimate should reach the pose estimator, and records why not.
 *
 * <p>This is a plain class with no hardware in it, so every rule is unit tested
 * (src/test/java/frc/robot/vision/VisionFilterTest.java) and can be replayed against a match log
 * with the 9584-log-analyzer's tools/vision_replay.py and tools/localization_replay.py, which
 * implement the same rules.
 *
 * <p>Rules are checked in a fixed order and the FIRST one that fails is the reason logged. Every
 * threshold is in {@link Config} with the evidence for its default next to it. Change a threshold
 * there, not by adding an if-statement somewhere else.
 *
 * <p>The only state in here is the short history of recent single-tag estimates that the
 * recovery rule needs (see {@link RejectReason#ACCEPTED_RECOVERY}).
 */
public final class VisionFilter {

    /**
     * The filter's thresholds. Defaults come from the 2026 robot and its mttd logs; treat them as
     * starting points to re-check against this season's logs, not as facts.
     *
     * @param fieldLengthMeters        from the season's AprilTag field layout
     * @param fieldWidthMeters         from the season's AprilTag field layout
     * @param fieldMarginMeters        how far outside the walls still counts as on the field
     * @param maxHeadingErrorDegrees   MegaTag2 vs gyro (2026: 15, added after mttd q8)
     * @param maxSingleTagYawRateRadPerSec single-tag estimates are dropped above this spin rate
     *                                 (2026: 3.0 rad/s; multi-tag estimates are kept)
     * @param maxTagDistanceMeters     beyond this, tags are too small to solve accurately
     *                                 (971's cos and 9584's early filter both used 5 m)
     * @param maxSingleTagAmbiguity    2026 VisionSubsystem used 0.2
     * @param maxSingleTagCorrectionMeters a single-tag estimate further than this from the current
     *                                 pose is rejected unless a recovery rule applies. Multi-tag
     *                                 estimates are exempt. (mttd q8 jumps were single-tag
     *                                 estimates 2-5 m off; the analyzer's replay suggests 1.0 m.)
     * @param recoveryAgreeingEstimates how many consecutive single-tag estimates (this one
     *                                 included) must agree on the robot's position before one
     *                                 beyond the cap is accepted. q68's recoveries delivered 3
     *                                 agreeing frames within 0.1 s; a bad solve repeats a pose
     *                                 too, so this is not proof, only strong evidence.
     * @param recoveryAgreementMeters  how close "agree" is (q68 recovery frames: within 0.1 m)
     * @param recoveryWindowSeconds    older estimates than this do not count as agreeing
     * @param fieldCenterToleranceMeters / fieldCenterHeadingToleranceDegrees how close to "exactly
     *                                 field center, facing 0" counts as the bad-solve signature
     *                                 (mttd: 8.27, 4.03 on a 16.54 x 8.07 field; the analyzer's
     *                                 replay uses the same 0.05 m and 0.5 deg)
     */
    public record Config(
        double fieldLengthMeters,
        double fieldWidthMeters,
        double fieldMarginMeters,
        double maxHeadingErrorDegrees,
        double maxSingleTagYawRateRadPerSec,
        double maxTagDistanceMeters,
        double maxSingleTagAmbiguity,
        double maxSingleTagCorrectionMeters,
        int recoveryAgreeingEstimates,
        double recoveryAgreementMeters,
        double recoveryWindowSeconds,
        double fieldCenterToleranceMeters,
        double fieldCenterHeadingToleranceDegrees) {

        public static Config defaults(double fieldLengthMeters, double fieldWidthMeters) {
            return new Config(fieldLengthMeters, fieldWidthMeters, 0.1, 15.0, 3.0, 5.0, 0.2, 1.0,
                3, 0.3, 1.0, 0.05, 0.5);
        }
    }

    /**
     * The verdict on one estimate, plus how far it disagreed with where the robot thought it was.
     * The residuals are logged whether or not the estimate was accepted, because the rejected ones
     * are exactly the ones worth looking at.
     */
    public record Decision(RejectReason reason, double residualMeters, double residualDegrees) {
        public boolean accepted() {
            return reason.isAccepted();
        }
    }

    /** A single-tag estimate that reached the correction-cap rule: where and when. */
    private record Candidate(double timestampSeconds, Translation2d position) {}

    private final Config config;
    private final ArrayDeque<Candidate> recentSingleTag = new ArrayDeque<>();

    public VisionFilter(Config config) {
        this.config = config;
    }

    public Config config() {
        return config;
    }

    /** As {@link #evaluate(VisionMeasurement, Pose2d, double, double, double)} with no odometry uncertainty. */
    public Decision evaluate(
        VisionMeasurement m, Pose2d robotPose, double yawRateRadPerSec, double lastTimestampSeconds) {
        return evaluate(m, robotPose, yawRateRadPerSec, lastTimestampSeconds, 0.0);
    }

    /**
     * @param m                   the estimate
     * @param robotPose           the fused pose right now (what this estimate would correct)
     * @param yawRateRadPerSec    how fast the robot is rotating
     * @param lastTimestampSeconds capture time of the last estimate seen from this camera, or NaN
     * @param odometryUncertaintyMeters how far the odometry may have drifted since it was last
     *                            corrected (OdometryTrust); 0 if unknown
     */
    public Decision evaluate(
        VisionMeasurement m, Pose2d robotPose, double yawRateRadPerSec, double lastTimestampSeconds,
        double odometryUncertaintyMeters) {

        double residualMeters = m.pose().getTranslation().getDistance(robotPose.getTranslation());
        double residualDegrees = m.pose().getRotation().minus(robotPose.getRotation()).getDegrees();
        RejectReason reason = check(m, residualMeters, Math.abs(residualDegrees),
            yawRateRadPerSec, lastTimestampSeconds, odometryUncertaintyMeters);
        return new Decision(reason, residualMeters, residualDegrees);
    }

    private RejectReason check(VisionMeasurement m, double residualMeters, double headingErrorDegrees,
        double yawRateRadPerSec, double lastTimestampSeconds, double odometryUncertaintyMeters) {

        if (m.tagCount() <= 0) {
            return RejectReason.NO_TAGS;
        }
        if (m.timestampSeconds() == lastTimestampSeconds) {
            return RejectReason.DUPLICATE;
        }
        if (isFieldCenterSignature(m.pose())) {
            return RejectReason.FIELD_CENTER;
        }
        if (!onField(m.pose())) {
            return RejectReason.OFF_FIELD;
        }
        if (m.megaTag2() && headingErrorDegrees > config.maxHeadingErrorDegrees()) {
            return RejectReason.HEADING_MISMATCH;
        }
        boolean singleTag = m.tagCount() == 1;
        if (singleTag && Math.abs(yawRateRadPerSec) > config.maxSingleTagYawRateRadPerSec()) {
            return RejectReason.SPINNING;
        }
        if (m.avgTagDistMeters() > config.maxTagDistanceMeters()) {
            return RejectReason.TOO_FAR;
        }
        if (singleTag && m.maxAmbiguity() > config.maxSingleTagAmbiguity()) {
            return RejectReason.AMBIGUOUS;
        }
        if (!singleTag) {
            return RejectReason.ACCEPTED;
        }
        // Single tag, passed everything else: it counts as evidence for the recovery rule whether
        // or not it is accepted now.
        int agreeing = recordAndCountAgreeing(m);
        if (residualMeters <= config.maxSingleTagCorrectionMeters()) {
            return RejectReason.ACCEPTED;
        }
        if (residualMeters <= config.maxSingleTagCorrectionMeters() + odometryUncertaintyMeters) {
            return RejectReason.ACCEPTED_UNCERTAIN_ODOMETRY;
        }
        if (agreeing >= config.recoveryAgreeingEstimates()) {
            return RejectReason.ACCEPTED_RECOVERY;
        }
        return RejectReason.LARGE_CORRECTION;
    }

    /**
     * Adds this estimate to the recent single-tag history, drops entries older than the window,
     * and returns how many entries (this one included) lie within the agreement distance of it.
     */
    private int recordAndCountAgreeing(VisionMeasurement m) {
        double now = m.timestampSeconds();
        Translation2d here = m.pose().getTranslation();
        for (Iterator<Candidate> it = recentSingleTag.iterator(); it.hasNext();) {
            if (now - it.next().timestampSeconds() > config.recoveryWindowSeconds()) {
                it.remove();
            }
        }
        recentSingleTag.addLast(new Candidate(now, here));
        int agreeing = 0;
        for (Candidate c : recentSingleTag) {
            if (c.position().getDistance(here) <= config.recoveryAgreementMeters()) {
                agreeing++;
            }
        }
        return agreeing;
    }

    /** Forget the recent single-tag history (pose reset). */
    public void clearHistory() {
        recentSingleTag.clear();
    }

    /** True for the known bad solve: exactly field center, facing exactly 0 degrees. */
    public boolean isFieldCenterSignature(Pose2d pose) {
        double dx = pose.getX() - config.fieldLengthMeters() / 2.0;
        double dy = pose.getY() - config.fieldWidthMeters() / 2.0;
        return Math.hypot(dx, dy) < config.fieldCenterToleranceMeters()
            && Math.abs(pose.getRotation().getDegrees()) < config.fieldCenterHeadingToleranceDegrees();
    }

    private boolean onField(Pose2d pose) {
        double x = pose.getX();
        double y = pose.getY();
        double margin = config.fieldMarginMeters();
        return Double.isFinite(x) && Double.isFinite(y)
            && x >= -margin && x <= config.fieldLengthMeters() + margin
            && y >= -margin && y <= config.fieldWidthMeters() + margin;
    }
}
