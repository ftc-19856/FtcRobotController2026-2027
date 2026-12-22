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
    // Keep the original power over the last 14 degrees to reduce overshoot.
    private static final int APPROACH_TICKS = 60;
    // Start reducing speed about 38 degrees out so the faster sweep has room to settle.
    private static final int FULL_AIM_POWER_TICKS = 160;
    private static final double MIN_POWER = 0.05;
    private static final double APPROACH_POWER = 0.15;
    private static final double FULL_AIM_POWER = 0.35;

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

    /** Allow extra power for large aiming moves and taper it away as aim converges. */
    static double movementPower(int target, int actual, boolean aiming) {
        double error = Math.abs((double) target - actual);
        if (!aiming || error <= APPROACH_TICKS) {
            return Math.max(MIN_POWER, APPROACH_POWER * Math.min(1, error / APPROACH_TICKS));
        }
        return APPROACH_POWER + (FULL_AIM_POWER - APPROACH_POWER) * aimRamp(error);
    }

    private static double aimRamp(double ticks) {
        return Math.max(0, Math.min(1, (ticks - APPROACH_TICKS) / (FULL_AIM_POWER_TICKS - APPROACH_TICKS)));
    }
}
