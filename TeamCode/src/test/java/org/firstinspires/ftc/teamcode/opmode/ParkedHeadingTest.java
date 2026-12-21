package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class ParkedHeadingTest {
    private static final double LOOP = 0.05;
    private final ParkedHeading parked = new ParkedHeading();
    private double time; // Runs on across calls to run().

    private static Pose at(double degrees) { return new Pose(132, 109, Math.toRadians(degrees)); }

    /** Runs a parked robot whose Pinpoint heading changes at this rate; returns the final heading. */
    private double run(double startDegrees, double degreesPerSecond, double seconds, int jitterTicks) {
        double heading = startDegrees;
        for (int i = 0; i * LOOP < seconds; i++, time += LOOP) {
            int jitter = i % 2 == 0 ? jitterTicks : -jitterTicks;
            Pose fixed = parked.update(1000 + jitter, -500 - jitter, at(heading), time);
            if (fixed != null) heading = Math.toDegrees(fixed.heading());
            heading += degreesPerSecond * LOOP;
        }
        return heading;
    }

    @Test public void theCreepMeasuredOnTheRobotIsCancelled() {
        assertEquals(270, run(270, -2.1 / 60, 120, 0), 0.25);
        assertEquals(-4.2, parked.cancelledDegrees(), 0.25);
    }

    @Test public void smallPodJitterAndTheZeroHeadingWrapDoNotMatter() {
        assertEquals(0, run(0, -2.1 / 60, 120, 3), 0.25);
    }

    @Test public void aTurnThatRollsThePodsIsKept() {
        for (double degreesPerSecond : new double[] {0.03, 0.1, 1, 90}) {
            parked.clear();
            for (int i = 0; i <= 1000; i++) {
                double turned = i * LOOP * degreesPerSecond;
                assertNull(parked.update((int) (53 * turned), (int) (-59 * turned), at(270 + turned), i * LOOP));
            }
        }
    }

    @Test public void aPushThatPivotsWithoutRollingThePodsIsKept() {
        for (double degreesPerSecond : new double[] {0.5, 1, 10, 90}) {
            run(270, 0, 120, 0); // Being parked for a long time must not make a push look like creep.
            assertEquals(270 + 2 * degreesPerSecond, run(270, degreesPerSecond, 2, 0), 0.01);
            assertEquals(0, parked.cancelledDegrees(), 0);
        }
    }

    @Test public void clearForgetsTheParkedPose() {
        parked.update(0, 0, at(270), 0);
        assertNotNull(parked.update(0, 0, at(270.25), 2));
        parked.clear();
        assertNull(parked.update(0, 0, at(270.25), 4));
        assertNull(parked.update(0, 0, at(270.25), 6));
    }
}
