package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class HiveSideSelectorTest {
    @Test public void startsOnTheNearestSideForBothAlliances() {
        HiveSideSelector blue = new HiveSideSelector(83, 55);
        HiveSideSelector red = new HiveSideSelector(57, 83);

        blue.update(68.5);
        red.update(70.5);
        assertEquals(55, blue.targetY(), 0);
        assertEquals(83, red.targetY(), 0);

        blue.reset();
        red.reset();
        blue.update(69.5);
        red.update(69.5);
        assertEquals(83, blue.targetY(), 0);
        assertEquals(57, red.targetY(), 0);
    }

    @Test public void switchesAfterCrossingTheMarginInEitherDirection() {
        HiveSideSelector blue = new HiveSideSelector(83, 55);
        blue.update(68);
        blue.update(70.9);
        assertEquals(55, blue.targetY(), 0);
        blue.update(71.1);
        assertEquals(83, blue.targetY(), 0);
        blue.update(Double.NaN);
        blue.update(67.1);
        assertEquals(83, blue.targetY(), 0);
        blue.update(66.9);
        assertEquals(55, blue.targetY(), 0);
    }
}
