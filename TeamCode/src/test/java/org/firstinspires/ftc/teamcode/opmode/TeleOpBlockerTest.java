package org.firstinspires.ftc.teamcode.opmode;

import org.junit.Test;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class TeleOpBlockerTest {
    private final TeleOpBlocker feed = new TeleOpBlocker();

    @Test public void waitsForStableSpeedAndClosesBetweenBalls() {
        assertFalse(feed.shouldOpen(true, 1400, 0, 0));
        assertFalse(feed.shouldOpen(true, 1400, -1200, 1));
        assertFalse(feed.shouldOpen(true, 1400, -1400, 2));
        assertFalse(feed.shouldOpen(true, 1400, -1400, 2.06));
        assertTrue(feed.shouldOpen(true, 1400, -1400, 2.09));
        assertFalse(feed.shouldOpen(true, 1400, -1280, 2.10));
        assertFalse(feed.shouldOpen(true, 1400, -1400, 2.30));
        assertTrue(feed.shouldOpen(true, 1400, -1400, 2.39));
        assertFalse(feed.shouldOpen(true, 1400, -1480, 2.4));
    }

    @Test public void toleranceIncludesBothThreePercentBoundaries() {
        assertFalse(TuningFlywheelControl.atSpeed(1400, -1357));
        assertTrue(TuningFlywheelControl.atSpeed(1400, -1358));
        assertTrue(TuningFlywheelControl.atSpeed(1400, 1442));
        assertFalse(TuningFlywheelControl.atSpeed(1400, 1443));
        assertFalse(TuningFlywheelControl.atSpeed(1321, -1480));
        assertFalse(TuningFlywheelControl.atSpeed(1288, 1440));
    }

    @Test public void releaseCancelsFeedAndSwitchingOffForcesClosedEvenWhileCoasting() {
        assertFalse(feed.shouldOpen(true, 1400, 1200, 0));
        assertFalse(feed.shouldOpen(false, 1400, 1400, 1));
        assertFalse(feed.shouldOpen(false, 1400, 1400, 1.1));
        assertTrue(feed.shouldOpen(true, 1400, 1400, 1.2));
        assertFalse(feed.shouldOpen(false, 1400, 1400, 1.3));
        assertTrue(feed.shouldOpen(true, 1400, 1400, 1.4));
        assertFalse(feed.shouldOpen(true, 0, 1400, 1.5));
        assertFalse(feed.shouldOpen(true, 0, 0, 2));
        assertFalse(feed.shouldOpen(true, 1400, 1400, 2.1));
    }

    @Test public void invalidReadingsAndTargetChangesRequireFreshRecovery() {
        assertFalse(feed.shouldOpen(true, 1400, 1400, 0));
        assertTrue(feed.shouldOpen(true, 1400, 1400, .1));
        assertFalse(feed.shouldOpen(true, 1400, Double.NaN, .2));
        assertFalse(feed.shouldOpen(true, 1400, 1400, .3));
        assertFalse(feed.shouldOpen(true, 1550, 1400, .4));
        assertFalse(feed.shouldOpen(true, 1550, 1550, .5));
        assertTrue(feed.shouldOpen(true, 1550, 1550, .6));
        assertFalse(feed.shouldOpen(true, Double.POSITIVE_INFINITY, 1550, .7));
        assertFalse(feed.shouldOpen(true, 1550, Double.POSITIVE_INFINITY, .8));
        assertFalse(feed.shouldOpen(true, Double.NaN, 1550, .9));
        assertFalse(feed.shouldOpen(true, 1550, 1550, Double.NaN));
    }
}
