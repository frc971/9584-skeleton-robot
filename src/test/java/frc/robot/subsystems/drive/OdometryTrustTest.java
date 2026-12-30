package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** OdometryTrust against the situations in the 2026 mttd logs. */
class OdometryTrustTest {
    private static final double kSlipAmps = 70.0;
    private static final double kDt = 0.02;
    /** 2026 robot: modules 10 in forward/back, 9.25 in left/right of center. */
    private static final Translation2d[] kLocations = {
        new Translation2d(0.254, 0.235), new Translation2d(0.254, -0.235),
        new Translation2d(-0.254, 0.235), new Translation2d(-0.254, -0.235)
    };

    private final OdometryTrust trust = new OdometryTrust(OdometryTrust.Config.defaults(kSlipAmps), kLocations);

    private static SwerveModuleVelocity[] allForward(double speed) {
        SwerveModuleVelocity[] s = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            s[i] = new SwerveModuleVelocity(speed, Rotation2d.ZERO);
        }
        return s;
    }

    private static double[] amps(double a) {
        return new double[] { a, a, a, a };
    }

    @Test
    void normalDrivingAddsOnlyTheDriftFraction() {
        // 2 m/s for 5 s = 10 m with the motors well under the slip current.
        for (int i = 0; i < 250; i++) {
            trust.update(kDt, allForward(2.0), 0.0, amps(20.0));
        }
        assertFalse(trust.pushing());
        assertFalse(trust.skidding());
        assertEquals(0.2, trust.uncertaintyMeters(), 0.02);
        assertEquals(Math.hypot(0.1, 0.2), trust.stateStdDevMeters(), 0.02);
    }

    /** q68: 35 s pinned against another robot, wheels turning at 2.5 m/s with 60+ A stator. */
    @Test
    void pushingCountsTheWholeDistanceAsSuspect() {
        for (int i = 0; i < 100; i++) {
            trust.update(kDt, allForward(2.5), 0.0, amps(65.0));
        }
        assertTrue(trust.pushing());
        assertEquals(5.0, trust.uncertaintyMeters(), 0.05);
        assertEquals(5.0, trust.stateStdDevMeters(), 0.01); // capped at maxStdDevMeters
    }

    @Test
    void oneWheelAtTheLimitIsEnough() {
        trust.update(kDt, allForward(1.0), 0.0, new double[] { 10, 10, 10, 65 });
        assertTrue(trust.pushing());
    }

    @Test
    void uncertaintyIsCapped() {
        for (int i = 0; i < 100_000; i++) {
            trust.update(kDt, allForward(4.0), 0.0, amps(70.0));
        }
        assertEquals(20.0, trust.uncertaintyMeters(), 1e-9);
    }

    @Test
    void oneModuleSpinningAloneIsASkid() {
        SwerveModuleVelocity[] s = allForward(0.0);
        s[2] = new SwerveModuleVelocity(2.0, Rotation2d.ZERO);
        trust.update(kDt, s, 0.0, amps(20.0));
        assertTrue(trust.skidding());
        assertEquals(1.5, trust.skidMetersPerSec(), 1e-9); // 2.0 minus the 0.5 mean
    }

    @Test
    void rotatingInPlaceIsNotASkid() {
        // Each wheel moves tangentially at omega * |r|; after removing rotation they all agree on 0.
        double omega = 2.0;
        SwerveModuleVelocity[] s = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            Translation2d r = kLocations[i];
            Translation2d v = new Translation2d(-omega * r.getY(), omega * r.getX());
            s[i] = new SwerveModuleVelocity(v.getNorm(), v.getAngle().orElse(Rotation2d.ZERO));
        }
        trust.update(kDt, s, omega, amps(20.0));
        assertFalse(trust.skidding());
        assertEquals(0.0, trust.skidMetersPerSec(), 1e-9);
        assertEquals(0.0, trust.lastLoopDistanceMeters(), 1e-9);
    }

    @Test
    void acceptedEstimateLeavesWhatTheKalmanUpdateLeaves() {
        for (int i = 0; i < 100; i++) {
            trust.update(kDt, allForward(2.5), 0.0, amps(65.0));
        }
        double before = trust.uncertaintyMeters();
        assertTrue(before > 4.0);
        // State std dev 5 m vs vision 0.1 m: gain ~0.98, so an 8 m residual leaves ~0.16 m plus 0.1.
        double k = OdometryTrust.kalmanGain(trust.stateStdDevMeters(), 0.1);
        trust.onVisionAccepted(8.0, 0.1);
        assertEquals(0.1 + (1 - k) * 8.0, trust.uncertaintyMeters(), 1e-9);
        assertTrue(trust.uncertaintyMeters() < 0.3);
    }

    @Test
    void kalmanGainMatchesWpilibFormula() {
        // CTRE/WPILib defaults: state 0.1, vision 0.9 -> q=0.01, r=0.81, k = 0.01/(0.01+0.09) = 0.1
        assertEquals(0.1, OdometryTrust.kalmanGain(0.1, 0.9), 1e-9);
        // A 2026 single-tag estimate at 1 m (std 0.08) against the default state: k ~ 0.56
        assertEquals(0.01 / (0.01 + Math.sqrt(0.01 * 0.0064)), OdometryTrust.kalmanGain(0.1, 0.08), 1e-9);
        assertEquals(0.0, OdometryTrust.kalmanGain(0.0, 0.1), 1e-9);
    }

    @Test
    void resetZeroesEverything() {
        trust.update(kDt, allForward(2.5), 0.0, amps(65.0));
        trust.reset();
        assertEquals(0.0, trust.uncertaintyMeters(), 1e-9);
        assertFalse(trust.pushing());
        assertEquals(0.1, trust.stateStdDevMeters(), 1e-9);
    }
}
