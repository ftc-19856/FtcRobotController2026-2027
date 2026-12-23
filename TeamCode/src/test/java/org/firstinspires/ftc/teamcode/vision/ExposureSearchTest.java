package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ExposureSearchTest {
    private static final ExposureSearch.Settings PAGE = new ExposureSearch.Settings(2916, 9.6);

    /** A room this many times brighter than one where exposure 1000 gain 10 gives brightness 90. */
    private static class Room implements ExposureSearch.Camera {
        double light;
        double highlight = 1.7;
        double readsFrom = 0, readsTo = 0; // Light on the sensor between which the target reads.
        double maxExposureToRead = 1e9;
        ExposureSearch.Settings now;

        Room(double light) { this.light = light; }

        double onSensor() { return light * now.exposure * now.gain / 10000; }

        @Override public void apply(ExposureSearch.Settings settings) {
            assertTrue(settings.exposure >= 2 && settings.exposure <= 3300.001);
            assertTrue(settings.gain >= 1 && settings.gain <= 45.001);
            now = settings;
        }

        @Override public double[] brightness() {
            double median = 90 * Math.pow(onSensor(), 1 / 2.2);
            return new double[] {Math.min(255, median), Math.min(255, median * highlight)};
        }

        @Override public double reading() {
            return onSensor() >= readsFrom && onSensor() <= readsTo && now.exposure <= maxExposureToRead ? 4 : 0;
        }
    }

    @Test public void brightnessIsMatchedInDimAndBrightRooms() throws Exception {
        for (ExposureSearch.Ramp ramp : ExposureSearch.Target.TAGS.ramps) {
            for (double light : new double[] {0.2, 1, 5, 50}) {
                Room room = new Room(light);
                room.apply(ramp.settings(ExposureSearch.matchBrightness(room, ramp, 90, 235)));
                assertEquals("light " + light, 90, room.brightness()[0], 4);
            }
        }
    }

    @Test public void brightHighlightsDarkenThePicture() throws Exception {
        Room room = new Room(1);
        room.highlight = 4;
        room.apply(ExposureSearch.STEADY.settings(
                ExposureSearch.matchBrightness(room, ExposureSearch.STEADY, 90, 235)));
        assertEquals(235, room.brightness()[1], 12);
    }

    @Test public void calibrationPicksTheMiddleOfWhatReads() throws Exception {
        Room room = new Room(1);
        room.readsFrom = 0.25;
        room.readsTo = 1.5;
        ExposureSearch.Found found = ExposureSearch.calibrate(room, PAGE, 90, 235, ExposureSearch.Target.TAGS);
        assertEquals(4, found.reading, 0);
        assertEquals(found.settings, room.now);
        // Still reads with the light half again brighter or dimmer.
        room.light = 1.5;
        assertEquals(4, room.reading(), 0);
        room.light = 1 / 1.5;
        assertEquals(4, room.reading(), 0);
    }

    @Test public void calibrationUsesTheRampThatReads() throws Exception {
        Room room = new Room(0.3);
        room.readsFrom = 0.9;
        room.readsTo = 2;
        room.maxExposureToRead = 1700.001;
        assertEquals(4, ExposureSearch.calibrate(room, PAGE, 90, 235, ExposureSearch.Target.TAGS).reading, 0);
        assertTrue(room.now.exposure <= 1700.001);
    }

    @Test public void calibrationKeepsCurrentSettingsIfOnlyTheyRead() throws Exception {
        Room room = new Room(0.001);
        room.readsFrom = 0.00279;
        room.readsTo = 0.00281;
        assertEquals(PAGE, ExposureSearch.calibrate(room, PAGE, 90, 235, ExposureSearch.Target.TAGS).settings);
        assertEquals(PAGE, room.now);
    }

    @Test public void calibrationReportsWhenNothingReads() throws Exception {
        Room room = new Room(1);
        room.readsFrom = 1e6;
        room.readsTo = 1e7;
        assertNull(ExposureSearch.calibrate(room, PAGE, 90, 235, ExposureSearch.Target.TAGS));
        assertEquals(PAGE, room.now);
    }

    @Test public void pollenBreaksTiesNearTheBrightnessMatchInsteadOfTheDarkestSetting() throws Exception {
        // Recorded close-range sweep. Both the darkest setting and one just below
        // the brightness match saw the ball in every frame.
        Room room = new Room(1) {
            final double[] scores = {1, 0, 0, .05, .8, 1, .5, .7, 0, 0, 0, 0, 0};
            int index = -1;
            @Override public double reading() {
                if (index < 0) {
                    index = 0;
                    return 1; // Previously saved setting.
                }
                return scores[index++];
            }
        };
        ExposureSearch.Found found = ExposureSearch.calibrate(room, PAGE, 90, 235, ExposureSearch.Target.POLLEN);
        assertEquals(1, found.reading, 0);
        assertTrue(room.brightness()[0] > 65);
        assertTrue(room.brightness()[0] < 90);
    }

    @Test public void distantPollenCanGrowFromAFragmentWithoutSwitchingToAnotherBall() {
        assertTrue(LimelightCalibrator.samePollen(0.7, 0.1459 / 0.0111));
        assertFalse(LimelightCalibrator.samePollen(3, 0.1459 / 0.0111));
        assertFalse(LimelightCalibrator.samePollen(0.7, 0.0111 / 0.1459));
        assertFalse(LimelightCalibrator.samePollen(5, 1));
    }

    @Test public void nudgeBringsBackTheBrightnessForSmallChanges() throws Exception {
        for (double light : new double[] {0.75, 1, 1.3}) {
            Room room = new Room(light);
            ExposureSearch.nudge(room, new ExposureSearch.Settings(1000, 10), 90, 1.5);
            assertEquals("light " + light, 90, room.brightness()[0], 8);
        }
    }

    @Test public void nudgeNeverGoesPastItsLimit() throws Exception {
        for (double light : new double[] {0.001, 0.2, 10, 1000}) {
            Room room = new Room(light);
            ExposureSearch.Settings settings = ExposureSearch.nudge(room, new ExposureSearch.Settings(1000, 10), 90, 1.5);
            double times = settings.exposure * settings.gain / 10000;
            assertEquals(light < 1 ? 1.5 : 1 / 1.5, times, 1e-6);
            assertEquals(settings, room.now);
        }
    }

    @Test public void nudgeLeavesTheSavedValuesAloneInTheSameLight() throws Exception {
        Room room = new Room(1);
        ExposureSearch.Settings settings = ExposureSearch.nudge(room, new ExposureSearch.Settings(1000, 10), 90, 1.5);
        assertEquals(1000, settings.exposure, 0);
        assertEquals(10, settings.gain, 0);
    }

    @Test public void moreLightStaysInsideTheCameraLimits() {
        ExposureSearch.Settings brighter = new ExposureSearch.Settings(3300, 20).times(1.5);
        assertEquals(3300, brighter.exposure, 0);
        assertEquals(30, brighter.gain, 1e-9);
        brighter = new ExposureSearch.Settings(3300, 45).times(1.5);
        assertEquals(45, brighter.gain, 0);
    }

    @Test public void rampsOnlyGetBrighterAndCoverTheirWholeRange() {
        for (ExposureSearch.Ramp ramp : ExposureSearch.Target.TAGS.ramps) {
            double previous = 0;
            for (int i = 0; i <= 100; i++) {
                ExposureSearch.Settings s = ramp.settings(i / 100.0);
                assertTrue(s.exposure * s.gain > previous);
                previous = s.exposure * s.gain;
            }
            assertEquals(20, ramp.settings(-1).exposure, 1e-6);
            assertEquals(45, ramp.settings(2).gain, 1e-6);
        }
    }

    @Test public void percentilesComeFromTheCounts() {
        int[] counts = new int[256];
        for (int i = 0; i < 100; i++) counts[i]++;
        assertArrayEquals(new double[] {49, 89}, ExposureSearch.percentiles(counts), 0);
        counts = new int[256];
        counts[255] = 7;
        assertArrayEquals(new double[] {255, 255}, ExposureSearch.percentiles(counts), 0);
    }
}
