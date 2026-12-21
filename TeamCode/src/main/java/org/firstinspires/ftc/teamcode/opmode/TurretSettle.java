package org.firstinspires.ftc.teamcode.opmode;

/**
 * Decides when the turret motor runs and when it rests on its brake. Left running, the Hub's
 * position control never stops: on 12-21 it overshot by 8 ticks, stuck there for 1.5 s, then kept
 * building up against friction and slipping by 2 to 4 ticks with the target unchanged.
 */
final class TurretSettle {
    /** About 0.7 degree. Once stopped this close, rest. */
    static final int REST_TICKS = 3;
    /** About 1.4 degrees. Run again when a new target or a bump puts it further off than this. */
    static final int RUN_TICKS = 6;
    static final double STOPPED_SECONDS = 0.1;
    /** Slow down over the last 15 degrees or so, to overshoot less. */
    static final int SLOW_TICKS = 60;
    static final double MIN_POWER_FRACTION = 1.0 / 3;

    private boolean resting;
    private boolean sampled;
    private int stillTicks;
    private double stillSince;

    void reset() {
        resting = false;
        sampled = false;
    }

    /** Whether to rest on the brake this loop, rather than run to the target. */
    boolean rest(int target, int actual, double now) {
        long error = Math.abs((long) target - actual);
        if (!sampled || Math.abs((long) actual - stillTicks) > 1) {
            sampled = true;
            stillTicks = actual;
            stillSince = now;
        }
        if (resting) resting = error <= RUN_TICKS;
        else resting = error <= REST_TICKS && now - stillSince >= STOPPED_SECONDS;
        return resting;
    }

    /** Share of full turret power to run with at this distance from the target. */
    static double powerFraction(int target, int actual) {
        double error = Math.abs((double) target - actual);
        return Math.max(MIN_POWER_FRACTION, Math.min(1, error / SLOW_TICKS));
    }
}
