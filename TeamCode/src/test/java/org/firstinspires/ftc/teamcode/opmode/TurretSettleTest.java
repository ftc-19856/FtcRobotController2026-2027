package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TurretSettleTest {
    private final TurretSettle settle = new TurretSettle();

    @Test public void doesNotRestWhileSweepingPastTheTarget() {
        double now = 0;
        for (int ticks = -100; ticks >= -380; ticks -= 3, now += 0.02) {
            assertFalse(settle.rest(-332, ticks, now));
        }
    }

    @Test public void theOvershootSeenOnTheRobotIsCorrectedThenItStaysAtRest() {
        for (double now = 0; now < 1.5; now += 0.05) assertFalse(settle.rest(-332, -339, now));
        assertFalse(settle.rest(-332, -330, 1.5));
        assertTrue(settle.rest(-332, -330, 1.65));
        for (double now = 1.7; now < 60; now += 0.05) assertTrue(settle.rest(-332, -330, now));
    }

    @Test public void aTargetTickOfNoiseDoesNotWakeItButARealChangeDoes() {
        settle.rest(-332, -331, 0);
        assertTrue(settle.rest(-332, -331, 0.2));
        assertTrue(settle.rest(-333, -331, 0.3));
        assertTrue(settle.rest(-331, -331, 0.4));
        assertFalse(settle.rest(-340, -331, 0.5));
    }

    @Test public void aBumpWakesItAndResetStartsOver() {
        settle.rest(-332, -332, 0);
        assertTrue(settle.rest(-332, -332, 0.2));
        assertFalse(settle.rest(-332, -340, 0.3));
        settle.rest(-332, -332, 0.4);
        assertTrue(settle.rest(-332, -332, 0.6));
        settle.reset();
        assertFalse(settle.rest(-332, -332, 0.7));
    }

    @Test public void aimingKeepsTheOriginalPowerCloseToTheTarget() {
        assertEquals(0.15, TurretSettle.movementPower(-332, -272, true), 1e-9);
        assertEquals(0.075, TurretSettle.movementPower(-332, -302, true), 1e-9);
        assertEquals(0.05, TurretSettle.movementPower(-332, -331, true), 1e-9);
    }

    @Test public void largeAimingMovesUseMorePowerAndTaperInBothDirections() {
        assertEquals(0.35, TurretSettle.movementPower(-332, -100, true), 1e-9);
        assertEquals(0.35, TurretSettle.movementPower(332, 172, true), 1e-9);
        assertEquals(0.25, TurretSettle.movementPower(-332, -222, true), 1e-9);
        assertEquals(0.15, TurretSettle.movementPower(-332, -100, false), 1e-9);
    }

}
