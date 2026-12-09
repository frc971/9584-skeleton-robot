package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** Every rule in VisionFilter, plus the real 2026 failure it exists for. */
class VisionFilterTest {
    private static final double kLength = 16.54;
    private static final double kWidth = 8.07;
    private final VisionFilter filter = new VisionFilter(VisionFilter.Config.defaults(kLength, kWidth));

    private static final Pose2d kRobot = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(30));

    private static VisionMeasurement estimate(double x, double y, double headingDeg, int tags,
        double dist, double ambiguity) {
        return new VisionMeasurement("limelight-front", new Pose2d(x, y, Rotation2d.fromDegrees(headingDeg)),
            10.0, tags, dist, ambiguity, 30.0, true);
    }

    private RejectReason reason(VisionMeasurement m, double yawRate, double lastTimestamp) {
        return filter.evaluate(m, kRobot, yawRate, lastTimestamp).reason();
    }

    @Test
    void goodMultiTagEstimateIsAccepted() {
        var d = filter.evaluate(estimate(3.1, 4.0, 30, 2, 2.0, 0.0), kRobot, 0.0, Double.NaN);
        assertTrue(d.accepted());
        assertEquals(0.1, d.residualMeters(), 1e-9);
    }

    @Test
    void noTags() {
        assertEquals(RejectReason.NO_TAGS, reason(estimate(3, 4, 30, 0, 2, 0), 0, Double.NaN));
    }

    @Test
    void sameCaptureTwiceIsDuplicate() {
        assertEquals(RejectReason.DUPLICATE, reason(estimate(3, 4, 30, 2, 2, 0), 0, 10.0));
    }

    @Test
    void offField() {
        assertEquals(RejectReason.OFF_FIELD, reason(estimate(-1.0, 4, 30, 2, 2, 0), 0, Double.NaN));
        assertEquals(RejectReason.OFF_FIELD, reason(estimate(3, kWidth + 0.5, 30, 2, 2, 0), 0, Double.NaN));
        assertEquals(RejectReason.OFF_FIELD, reason(estimate(Double.NaN, 4, 30, 2, 2, 0), 0, Double.NaN));
    }

    /** 2026 mttd q8: field center facing 0 degrees while the gyro said otherwise. 5 m jump. */
    @Test
    void mttdFieldCenterBadSolveIsRejected() {
        var bad = estimate(8.27, 4.03, 0, 2, 3.0, 0.0);
        assertEquals(RejectReason.FIELD_CENTER, reason(bad, 0, Double.NaN));
    }

    @Test
    void offGyroEstimateAwayFromCenterIsHeadingMismatch() {
        var bad = estimate(3.0, 4.0, 90, 2, 2.0, 0.0);   // robot faces 30
        assertEquals(RejectReason.HEADING_MISMATCH, reason(bad, 0, Double.NaN));
    }

    /**
     * The same bad solve while the robot really IS facing 0 degrees: the heading check cannot see
     * it, and multi-tag estimates are exempt from LARGE_CORRECTION. Before FIELD_CENTER this was
     * ACCEPTED, a 5 m jump (found on a simSmoke log during the BLine auto).
     */
    @Test
    void fieldCenterBadSolveIsRejectedEvenWhenRobotFacesZero() {
        Pose2d facingZero = new Pose2d(3.0, 2.5, Rotation2d.kZero);
        var bad = new VisionMeasurement("ll", new Pose2d(8.27, 4.03, Rotation2d.kZero), 10, 2, 3.0, 0, 30, true);
        assertEquals(RejectReason.FIELD_CENTER, filter.evaluate(bad, facingZero, 0, Double.NaN).reason());
    }

    @Test
    void nearFieldCenterIsNotTheSignature() {
        Pose2d robot = new Pose2d(8.0, 4.0, Rotation2d.fromDegrees(5));
        // 20 cm from center, or at center but facing 5 degrees: real estimates, kept.
        var near = new VisionMeasurement("ll", new Pose2d(8.07, 4.035, Rotation2d.fromDegrees(5)), 10, 2, 2, 0, 30, true);
        var turned = new VisionMeasurement("ll", new Pose2d(8.27, 4.035, Rotation2d.fromDegrees(5)), 10, 2, 2, 0, 30, true);
        assertTrue(filter.evaluate(near, robot, 0, Double.NaN).accepted());
        assertTrue(filter.evaluate(turned, robot, 0, Double.NaN).accepted());
    }

    @Test
    void headingCheckIgnoresWrapAround() {
        Pose2d robot = new Pose2d(3, 4, Rotation2d.fromDegrees(179));
        var m = estimate(3, 4, -179, 2, 2, 0);
        assertTrue(filter.evaluate(m, robot, 0, Double.NaN).accepted());
    }

    @Test
    void headingCheckOnlyAppliesToMegaTag2() {
        var mt1 = new VisionMeasurement("ll", new Pose2d(3, 4, Rotation2d.fromDegrees(90)), 10, 2, 2, 0, 30, false);
        assertTrue(filter.evaluate(mt1, kRobot, 0, Double.NaN).accepted());
    }

    @Test
    void singleTagWhileSpinningIsRejectedButMultiTagIsNot() {
        assertEquals(RejectReason.SPINNING, reason(estimate(3, 4, 30, 1, 2, 0), 4.0, Double.NaN));
        assertEquals(RejectReason.ACCEPTED, reason(estimate(3, 4, 30, 2, 2, 0), 4.0, Double.NaN));
        assertEquals(RejectReason.SPINNING, reason(estimate(3, 4, 30, 1, 2, 0), -4.0, Double.NaN));
    }

    @Test
    void tooFar() {
        assertEquals(RejectReason.TOO_FAR, reason(estimate(3, 4, 30, 2, 6.0, 0), 0, Double.NaN));
    }

    @Test
    void ambiguousSingleTag() {
        assertEquals(RejectReason.AMBIGUOUS, reason(estimate(3, 4, 30, 1, 2, 0.5), 0, Double.NaN));
        assertEquals(RejectReason.ACCEPTED, reason(estimate(3, 4, 30, 2, 2, 0.5), 0, Double.NaN));
    }

    /** mttd q8: single-tag estimates 2-5 m from the pose, correct heading. */
    @Test
    void singleTagLargeCorrectionIsRejectedButMultiTagCanRecover() {
        assertEquals(RejectReason.LARGE_CORRECTION, reason(estimate(6.0, 4, 30, 1, 2, 0), 0, Double.NaN));
        assertEquals(RejectReason.ACCEPTED, reason(estimate(6.0, 4, 30, 2, 2, 0), 0, Double.NaN));
    }

    @Test
    void residualDegreesIsSigned() {
        var d = filter.evaluate(estimate(3, 4, 40, 2, 2, 0), kRobot, 0, Double.NaN);
        assertEquals(10.0, d.residualDegrees(), 1e-6);
    }

    // ---- recovery rules (added after mttd q68) ----

    private static VisionMeasurement singleTagAt(double x, double y, double timestamp) {
        return new VisionMeasurement("limelight-front", new Pose2d(x, y, Rotation2d.fromDegrees(30)),
            timestamp, 1, 1.0, 0.0, 30.0, true);
    }

    /** q68 at 253.7 s: pose 18 m off after 35 s of pushing; the single-tag estimate was right. */
    @Test
    void singleTagBeyondTheCapIsAcceptedWhenOdometryUncertaintyCoversIt() {
        var far = singleTagAt(11.0, 4.0, 1.0); // 8 m from kRobot
        assertEquals(RejectReason.LARGE_CORRECTION,
            filter.evaluate(far, kRobot, 0, Double.NaN, 0.0).reason());
        assertEquals(RejectReason.LARGE_CORRECTION,
            filter.evaluate(far, kRobot, 0, Double.NaN, 6.0).reason()); // 1.0 cap + 6.0 < 8
        var d = filter.evaluate(far, kRobot, 0, Double.NaN, 7.5);
        assertEquals(RejectReason.ACCEPTED_UNCERTAIN_ODOMETRY, d.reason());
        assertTrue(d.accepted());
    }

    /** q68 253.69-253.77 s: three single-tag frames within 0.1 m of each other, 18 m from the pose. */
    @Test
    void threeAgreeingSingleTagEstimatesRecoverThePose() {
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.37, 3.81, 253.69), 0, Double.NaN));
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.27, 3.83, 253.73), 0, Double.NaN));
        var d = filter.evaluate(singleTagAt(11.31, 3.81, 253.77), kRobot, 0, Double.NaN, 0.0);
        assertEquals(RejectReason.ACCEPTED_RECOVERY, d.reason());
        assertTrue(d.accepted());
    }

    @Test
    void disagreeingSingleTagEstimatesDoNotRecover() {
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 1.00), 0, Double.NaN));
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(13.0, 4.0, 1.02), 0, Double.NaN));
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 1.04), 0, Double.NaN));
        // A fourth that agrees with the first and third makes three agreeing: recovered.
        assertEquals(RejectReason.ACCEPTED_RECOVERY, reason(singleTagAt(11.1, 4.0, 1.06), 0, Double.NaN));
    }

    @Test
    void agreementOlderThanTheWindowDoesNotCount() {
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 1.0), 0, Double.NaN));
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 1.5), 0, Double.NaN));
        // 1.4 s after the first: it has aged out, so only the second and this one remain.
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 2.4), 0, Double.NaN));
        assertEquals(RejectReason.ACCEPTED_RECOVERY, reason(singleTagAt(11.0, 4.0, 2.45), 0, Double.NaN));
    }

    @Test
    void recoveryRulesNeverApplyToEstimatesAnotherRuleRejected() {
        // Field center three times in a row stays FIELD_CENTER: it never reaches the history.
        for (int i = 0; i < 3; i++) {
            var bad = new VisionMeasurement("limelight-front", new Pose2d(8.27, 4.03, Rotation2d.kZero),
                1.0 + 0.02 * i, 1, 1.0, 0.0, 30.0, true);
            assertEquals(RejectReason.FIELD_CENTER, filter.evaluate(bad, new Pose2d(), 0, Double.NaN, 50.0).reason());
        }
    }

    @Test
    void clearHistoryForgetsAgreement() {
        reason(singleTagAt(11.0, 4.0, 1.00), 0, Double.NaN);
        reason(singleTagAt(11.0, 4.0, 1.02), 0, Double.NaN);
        filter.clearHistory();
        assertEquals(RejectReason.LARGE_CORRECTION, reason(singleTagAt(11.0, 4.0, 1.04), 0, Double.NaN));
    }
}
