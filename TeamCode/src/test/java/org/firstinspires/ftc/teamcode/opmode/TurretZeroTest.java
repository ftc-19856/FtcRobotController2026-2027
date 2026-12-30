package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TurretZeroTest {
    private static final double TICKS = (-139 - 238) / -90.0;

    @Before @After public void forget() { TurretZero.forget(); }

    @Test public void firstStartTakesTheCurrentAngle() {
        assertFalse(TurretZero.known(12, TICKS));
        assertEquals(12, TurretZero.atStart(12, TICKS));
    }

    @Test public void restartingWithATurnedTurretKeepsTheRealZero() {
        TurretZero.atStart(12, TICKS);
        int turned60 = 12 + (int) Math.round(60 * TICKS);
        assertTrue(TurretZero.known(turned60, TICKS));
        assertEquals(12, TurretZero.atStart(turned60, TICKS));
        assertEquals(12, TurretZero.atStart(12 - (int) (90 * TICKS), -TICKS));
    }

    @Test public void aReadingBeyondTheTurretsTravelIsANewZero() {
        TurretZero.atStart(1000, TICKS);
        assertFalse(TurretZero.known(0, TICKS));
        assertEquals(0, TurretZero.atStart(0, TICKS));
    }

    @Test public void keepsZeroWhenRestartingAtTheClockwiseEnd() {
        TurretZero.set(12);
        for (int sign : new int[] {1, -1}) {
            double scale = sign * TICKS;
            int rear = 12 + (int) Math.round(-180 * scale);
            assertTrue(TurretZero.known(rear, scale));
            assertEquals(12, TurretZero.atStart(rear, scale));
            assertFalse(TurretZero.known(12 + (int) Math.round(120 * scale), scale));
        }
    }

    @Test public void xInInitReplacesTheZero() {
        TurretZero.atStart(12, TICKS);
        TurretZero.set(40);
        assertEquals(40, TurretZero.atStart(100, TICKS));
    }
}
