package org.firstinspires.ftc.teamcode.vision;

import java.io.IOException;
import java.util.Locale;

/** Finds the exposure and gain that suit the light. No camera or Android code, so it can be tested. */
final class ExposureSearch {
    /** Limelight web page limits: exposure 2-3300 in 0.01 ms, sensor gain 1-45. */
    static final double MAX_EXPOSURE = 3300, MAX_GAIN = 45;
    private static final int BRIGHTNESS_STEPS = 6;
    /** Levels tried either side of the brightness match; 0.1 is about twice or half the light. */
    private static final double SWEEP_STEP = 0.05;
    private static final int SWEEP_STEPS = 6;
    /** Settings that read this share of the best count as just as good. */
    private static final double AS_GOOD = 0.9;
    private static final int NUDGES = 3;
    private static final double CLOSE_ENOUGH = 0.08;

    /** Long exposures before noisy high gain, for when the robot holds still. */
    static final Ramp STEADY = new Ramp(new double[][] {{20, 6}, {1000, 6}, {1000, 15}, {MAX_EXPOSURE, 15},
            {MAX_EXPOSURE, MAX_GAIN}});
    /** Limits blur to the exposure the team tuned for POLLEN, for when the robot moves. */
    static final Ramp MOVING = new Ramp(new double[][] {{20, 6}, {1000, 6}, {1000, 20}, {1700, 30},
            {1700, MAX_GAIN}});

    enum Target {
        TAGS(STEADY, MOVING), POLLEN(MOVING);

        final Ramp[] ramps;

        Target(Ramp... ramps) { this.ramps = ramps; }
    }

    interface Camera {
        void apply(Settings settings) throws IOException, InterruptedException;
        /** Median and 90th percentile brightness, 0-255. */
        double[] brightness() throws IOException, InterruptedException;
        /** How well the target reads: tags per frame, or the share of frames showing the POLLEN. */
        double reading() throws IOException, InterruptedException;
    }

    static final class Settings {
        final double exposure, gain;

        Settings(double exposure, double gain) {
            this.exposure = exposure;
            this.gain = gain;
        }

        /** This much more (or less) light, shared between exposure and gain. */
        Settings times(double light) {
            double newExposure = Math.max(2, Math.min(MAX_EXPOSURE, exposure * Math.sqrt(light)));
            double newGain = Math.max(1, Math.min(MAX_GAIN, gain * light * exposure / newExposure));
            return new Settings(newExposure, newGain);
        }

        @Override public String toString() {
            return String.format(Locale.US, "exposure %.0f gain %.1f", exposure, gain);
        }
    }

    /** Settings from darkest (0) to brightest (1), in even steps of light. */
    static final class Ramp {
        private final double[][] points;
        private final double[] at;

        Ramp(double[][] points) {
            this.points = points;
            at = new double[points.length];
            for (int i = 1; i < points.length; i++) at[i] = at[i - 1] + Math.log(light(i) / light(i - 1));
        }

        private double light(int i) { return points[i][0] * points[i][1]; }

        Settings settings(double level) {
            double position = Math.max(0, Math.min(1, level)) * at[at.length - 1];
            int i = 1;
            while (i < at.length - 1 && position > at[i]) i++;
            double part = (position - at[i - 1]) / (at[i] - at[i - 1]);
            return new Settings(between(points[i - 1][0], points[i][0], part),
                    between(points[i - 1][1], points[i][1], part));
        }

        private static double between(double a, double b, double part) { return a * Math.pow(b / a, part); }
    }

    /** A setting and how well the target read with it. */
    static final class Found {
        final Settings settings;
        final double reading;
        private final int width;

        Found(Settings settings, double reading, int width) {
            this.settings = settings;
            this.reading = reading;
            this.width = width;
        }
    }

    /** The ramp level that gives this brightness without washing out the brightest tenth. */
    static double matchBrightness(Camera camera, Ramp ramp, double brightness, double maxHighlight)
            throws IOException, InterruptedException {
        double dark = 0, bright = 1;
        for (int i = 0; i < BRIGHTNESS_STEPS; i++) {
            double middle = (dark + bright) / 2;
            camera.apply(ramp.settings(middle));
            double[] seen = camera.brightness();
            if (seen[0] > brightness || seen[1] > maxHighlight) bright = middle;
            else dark = middle;
        }
        return (dark + bright) / 2;
    }

    /**
     * Tries settings around the brightness match on each ramp and picks the middle of the widest
     * stretch that reads best, so a small change in the light afterwards matters least. The current
     * settings stay if they read better. Null if nothing reads the target.
     */
    static Found calibrate(Camera camera, Settings current, double brightness, double maxHighlight, Target target)
            throws IOException, InterruptedException {
        camera.apply(current);
        double currentReading = camera.reading();
        Found best = null;
        for (Ramp ramp : target.ramps) {
            double match = matchBrightness(camera, ramp, brightness, maxHighlight);
            Found found = sweep(camera, ramp, match, target);
            if (found != null && (best == null || found.reading > best.reading / AS_GOOD
                    || (found.reading >= best.reading * AS_GOOD && found.width > best.width))) best = found;
        }
        if (currentReading > 0 && (best == null || best.reading < currentReading * AS_GOOD)) {
            best = new Found(current, currentReading, 1);
        }
        camera.apply(best == null ? current : best.settings);
        return best;
    }

    private static Found sweep(Camera camera, Ramp ramp, double match, Target target)
            throws IOException, InterruptedException {
        int count = 2 * SWEEP_STEPS + 1;
        double[] readings = new double[count];
        double most = 0;
        for (int i = 0; i < count; i++) {
            double level = match + (i - SWEEP_STEPS) * SWEEP_STEP;
            readings[i] = -1; // Past the end of the ramp there is nothing new to try.
            if (level < 0 || level > 1) continue;
            camera.apply(ramp.settings(level));
            readings[i] = camera.reading();
            most = Math.max(most, readings[i]);
        }
        if (most <= 0) return null;
        int middle = 0, bestWidth = 0;
        for (int i = 0; i < count; i++) {
            int start = i;
            while (i < count && readings[i] >= most * AS_GOOD) i++;
            int width = i - start;
            if (width == 0) continue;
            int candidate = start + (width - 1) / 2;
            // A nearby ball can read perfectly even at the darkest setting. On ties, favor
            // the middle closest to the measured brightness match for distant pollen.
            if (target == Target.POLLEN && width % 2 == 0 && candidate < SWEEP_STEPS) candidate++;
            boolean closer = Math.abs(candidate - SWEEP_STEPS) < Math.abs(middle - SWEEP_STEPS);
            if (width > bestWidth || (target == Target.POLLEN && width == bestWidth && closer)) {
                middle = candidate;
                bestWidth = width;
            }
        }
        return new Found(ramp.settings(match + (middle - SWEEP_STEPS) * SWEEP_STEP), readings[middle], bestWidth);
    }

    /**
     * Small changes to calibrated settings to bring back the brightness this same view had in normal
     * light, never by more than this many times the light. Leaves the result applied and returns it.
     */
    static Settings nudge(Camera camera, Settings calibrated, double normalBrightness, double maxAdjustment)
            throws IOException, InterruptedException {
        double limit = Math.max(1, maxAdjustment), light = 1;
        Settings settings = calibrated;
        camera.apply(settings);
        for (int i = 0; i < NUDGES; i++) {
            double ratio = Math.max(1, normalBrightness) / Math.max(1, camera.brightness()[0]);
            if (Math.abs(ratio - 1) <= CLOSE_ENOUGH) break;
            // Picture brightness rises more slowly than light does.
            double next = Math.max(1 / limit, Math.min(limit, light * Math.pow(ratio, 1.8)));
            if (Math.abs(next - light) < 0.01) break;
            light = next;
            settings = calibrated.times(light);
            camera.apply(settings);
        }
        return settings;
    }

    /** Median and 90th percentile of the values, from counts of each brightness 0-255. */
    static double[] percentiles(int[] counts) {
        long total = 0;
        for (int count : counts) total += count;
        double[] result = new double[2];
        long sum = 0;
        for (int value = 0; value < counts.length; value++) {
            long before = sum;
            sum += counts[value];
            if (before * 2 < total && sum * 2 >= total) result[0] = value;
            if (before * 10 < total * 9 && sum * 10 >= total * 9) result[1] = value;
        }
        return result;
    }

    private ExposureSearch() { }
}
