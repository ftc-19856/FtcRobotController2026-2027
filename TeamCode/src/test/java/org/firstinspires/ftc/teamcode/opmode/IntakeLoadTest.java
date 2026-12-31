package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class IntakeLoadTest {
    private double current;
    private int readings;
    private double now;
    // Any call besides reading the current, such as setting power, fails the test.
    private final IntakeLoad load = new IntakeLoad((DcMotorEx) Proxy.newProxyInstance(
            DcMotorEx.class.getClassLoader(), new Class<?>[] {DcMotorEx.class}, (proxy, method, args) -> {
                if (!method.getName().equals("getCurrent")) throw new AssertionError(method);
                readings++;
                return current;
            }));

    /** Runs the intake in 10 ms loops and returns how many warnings started. */
    private int run(double amps, double seconds) {
        current = amps;
        int warnings = 0;
        for (double end = now + seconds; now < end; now += 0.01) if (load.update(true, now)) warnings++;
        return warnings;
    }

    @Test public void warnsOnceWhileJammedAndEndsWhenTheLoadDrops() {
        assertEquals(0, run(2, 1));
        assertEquals(1, run(7, 2));
        assertTrue(load.jammed());
        assertEquals(0, run(4.5, 1)); // Only just under the limit: still jammed.
        assertTrue(load.jammed());
        assertEquals(0, run(2, 1));
        assertFalse(load.jammed());
        assertEquals(1, run(7, 1));
    }

    @Test public void startingUpAndGrabbingABallDoNotWarn() {
        assertEquals(0, run(9, 0.29));
        assertEquals(0, run(2, 0.5));
        assertEquals(0, run(7, 0.2));
        assertEquals(0, run(2, 0.5));
        assertFalse(load.jammed());
    }

    @Test public void reversingOrStoppingEndsTheWarning() {
        run(7, 1);
        assertTrue(load.jammed());
        assertFalse(load.update(false, now));
        assertFalse(load.jammed());
        assertEquals(0, run(7, 0.5)); // Counts from the start again.
    }

    @Test public void readsTheCurrentAtMostTwentyTimesASecondAndOnlyWhenOn() {
        run(2, 1.3);
        assertTrue("readings " + readings, readings >= 15 && readings <= 20);
        readings = 0;
        load.update(false, now);
        assertEquals(0, readings);
    }

    @Test public void aMotorWithoutCurrentReadingIsIgnored() {
        assertFalse(new IntakeLoad(null).update(true, 5));
    }
}
