package org.firstinspires.ftc.teamcode.opmode;

import org.junit.Test;

import static org.firstinspires.ftc.teamcode.opmode.AlliancePedroTurretTeleOp.shouldOpenBlocker;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class TeleOpBlockerTest {
    @Test public void waitsForMeasuredSpeedOnBothApproaches() {
        assertFalse(shouldOpenBlocker(true, false, 1321, -1480));
        assertFalse(shouldOpenBlocker(true, false, 1288, 1440));
        assertTrue(shouldOpenBlocker(true, false, 1321, -1340));
        assertTrue(shouldOpenBlocker(true, false, 1288, 1320));
        assertTrue(shouldOpenBlocker(true, false, 1400, 1442));
        assertFalse(shouldOpenBlocker(true, false, 1400, 1443));
        assertFalse(shouldOpenBlocker(true, false, 1400, Double.NaN));
    }

    @Test public void releasingACancelsAndOpenBlockerDoesNotChatter() {
        assertFalse(shouldOpenBlocker(false, false, 1321, 1320));
        assertTrue(shouldOpenBlocker(true, true, 1321, 1380));
        assertFalse(shouldOpenBlocker(false, true, 1321, 1380));
    }

    @Test public void remainsManualWithShooterOffOrBelowTarget() {
        assertTrue(shouldOpenBlocker(true, false, 0, -1200));
        assertTrue(shouldOpenBlocker(true, false, 1400, -1200));
        assertFalse(shouldOpenBlocker(false, false, 0, 0));
    }
}
