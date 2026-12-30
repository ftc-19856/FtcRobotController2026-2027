package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TurretTrackingTest {
    private static final double EPSILON = 1e-9;
    private final TurretTracking tracking = new TurretTracking();

    @Test public void tracksClockwiseToTheRearAndMirrorsOnlyTheUnreachableSector() {
        double[] bearings = {89, 90, 100, 150, 180, 210, 260, 270, 271, -180};
        double[] commands = {89, 90, 60, -90, -180, -150, -100, -90, -89, -180};
        for (int i = 0; i < bearings.length; i++) {
            tracking.update(bearings[i], 0);
            assertEquals(commands[i], tracking.commandDegrees(), EPSILON);
            assertEquals(bearings[i] > 90 && bearings[i] < 180, tracking.mirroring());
        }
        assertFalse(tracking.blocksShooting(-180));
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

    @Test public void staysContinuousAndReversesAtTheRearWrap() {
        tracking.update(179.9, 0);
        assertEquals(-179.7, tracking.commandDegrees(), EPSILON);
        tracking.update(180.1, 0);
        assertEquals(-179.9, tracking.commandDegrees(), EPSILON);
        tracking.update(-175, -200);
        assertTrue(tracking.targetRate() > 0);
        tracking.update(179, 200);
        assertTrue(tracking.targetRate() > 0);
    }

    @Test public void startsBrakingBeforeTheBearingReversesAtEitherSide() {
        tracking.update(65, 200);
        assertEquals(200, tracking.targetRate(), EPSILON);
        tracking.update(85, 200);
        assertTrue(tracking.targetRate() < 0);
        tracking.update(-155, -200);
        assertEquals(-200, tracking.targetRate(), EPSILON);
        tracking.update(-175, -200);
        assertTrue(tracking.targetRate() > 0);
    }

    @Test public void limitsVelocityAndHandsOffTheOutwardMoveBeforeEitherEnd() {
        for (int sign : new int[] {1, -1}) {
            double scale = sign * 4.0;
            assertEquals(-sign * 1200, TurretTracking.limitedVelocity(-sign * 1500, 0, scale), EPSILON);
            assertEquals(sign * 425, TurretTracking.limitedVelocity(sign * 1100, sign * 284, scale), EPSILON);
            assertTrue(Double.isNaN(TurretTracking.limitedVelocity(sign * 900, sign * 305, scale)));
            assertEquals(-sign * 900, TurretTracking.limitedVelocity(-sign * 900, -sign * 360, scale), EPSILON);
            assertTrue(Double.isNaN(TurretTracking.limitedVelocity(-sign * 900, -sign * 665, scale)));
            assertEquals(sign * 900, TurretTracking.limitedVelocity(sign * 900, -sign * 721, scale), EPSILON);
        }
    }

    @Test public void roundsEncoderTargetsInwardAtBothLimits() {
        for (int sign : new int[] {1, -1}) {
            double scale = sign * 4.01;
            assertEquals(-sign * 721, TurretTracking.limitedTickOffset(-180, scale), EPSILON);
            assertEquals(sign * 360, TurretTracking.limitedTickOffset(90, scale), EPSILON);
            assertEquals(-sign * 597, TurretTracking.limitedTickOffset(-149, scale), EPSILON);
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
