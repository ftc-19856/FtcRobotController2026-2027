package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TurretTrackingTest {
    private static final double EPSILON = 1e-9;
    private final TurretTracking tracking = new TurretTracking();

    @Test public void rearBearingsMirrorAcrossTheWholeRearHalf() {
        double[] bearings = {89, 90, 100, 150, 180, 210, 260, 270, 271};
        double[] commands = {89, 90, 80, 30, 0, -30, -80, -90, -89};
        for (int i = 0; i < bearings.length; i++) {
            tracking.update(bearings[i], 0);
            assertEquals(commands[i], tracking.commandDegrees(), EPSILON);
            assertEquals(bearings[i] > 90 && bearings[i] < 270, tracking.mirroring());
        }
    }

    @Test public void immediatelyMatchesChassisRateEvenWithNoPositionError() {
        double leftTurn = TurretTracking.bearingRate(30, 0, 0, 0, Math.toRadians(230));
        tracking.update(10, leftTurn);
        assertEquals(-230, tracking.requestedVelocity(10), EPSILON);
        assertEquals(-257, tracking.requestedVelocity(13), EPSILON);
        assertEquals(-203, tracking.requestedVelocity(7), EPSILON);

        tracking.update(8, -leftTurn);
        assertEquals(230, tracking.requestedVelocity(8), EPSILON);
        tracking.update(8, 0);
        assertFalse(tracking.moving());
    }

    @Test public void compensatesForStrafingAcrossTheHive() {
        assertEquals(-Math.toDegrees(2), TurretTracking.bearingRate(30, 0, 0, 60, 0), EPSILON);
        assertEquals(0, TurretTracking.bearingRate(30, 30, 20, 20, 0), EPSILON);
    }

    @Test public void tracksThroughTheRearWrapInBothDirections() {
        for (int direction : new int[] {1, -1}) {
            tracking.update(direction * 179, direction * 230);
            assertEquals(-direction * 230, tracking.targetRate(), EPSILON);
            tracking.update(direction * 183, direction * 230);
            assertEquals(-direction * 230, tracking.targetRate(), EPSILON);
        }
    }

    @Test public void startsBrakingBeforeTheBearingReversesAtEitherSide() {
        for (int side : new int[] {1, -1}) {
            for (int direction : new int[] {1, -1}) {
                tracking.update(side * 90 - direction * 16, direction * 230);
                assertTrue(side * tracking.targetRate() > 200);
                tracking.update(side * 90 - direction * 10, direction * 230);
                assertTrue(side * tracking.targetRate() > 0);
                assertTrue(side * tracking.targetRate() < 100);
                tracking.update(side * 90 - direction * 4, direction * 230);
                assertTrue(side * tracking.targetRate() < 0);
                assertTrue(Math.abs(tracking.commandDegrees()) <= 90);
            }
        }
    }

    @Test public void limitsVelocityAndHandsOffTheOutwardMoveBeforeEitherEnd() {
        for (int direction : new int[] {1, -1}) {
            assertEquals(direction * 1200, TurretTracking.limitedVelocity(direction * 1500, 0, 377), EPSILON);
            assertEquals(direction * 425,
                    TurretTracking.limitedVelocity(direction * 1100, direction * 301, 377), EPSILON);
            assertTrue(Double.isNaN(TurretTracking.limitedVelocity(direction * 900, direction * 322, 377)));
            assertTrue(Double.isNaN(TurretTracking.limitedVelocity(direction * 900, direction * 378, 377)));
            assertEquals(-direction * 900,
                    TurretTracking.limitedVelocity(-direction * 900, direction * 378, 377), EPSILON);
        }
    }

    @Test public void invalidRatesUseStationaryAimAndShotsRequireTheRealBearing() {
        tracking.update(30, Double.NaN);
        assertFalse(tracking.moving());
        assertEquals(30, tracking.commandDegrees(), EPSILON);
        tracking.update(30, 660);
        assertFalse(tracking.moving());
        tracking.update(30, 230);
        assertFalse(tracking.blocksShooting(30));
        assertTrue(tracking.blocksShooting(tracking.commandDegrees()));
        tracking.update(140, 0);
        assertTrue(tracking.blocksShooting(40));
    }
}
