package org.firstinspires.ftc.teamcode.opmode;

/**
 * The turret encoder reading that means straight ahead, kept between OpModes. TeleOp always aims,
 * so the turret is usually turned when it stops; taking its angle at the next START as straight
 * ahead would throw off every shot by that angle.
 *
 * <p>In memory on purpose: the encoder count and this value are both lost at power off.
 */
final class TurretZero {
    /** A little past the 90 degree travel limit. Further out, the encoder must have been reset. */
    static final double MAX_DEGREES = 110;

    private static Integer ticks;

    private TurretZero() { }

    static synchronized boolean known(int current, double ticksPerDegree) {
        return ticks != null && Math.abs((double) current - ticks) <= MAX_DEGREES * Math.abs(ticksPerDegree);
    }

    /** The remembered zero, or the current reading if there is none that fits. Remembers the result. */
    static synchronized int atStart(int current, double ticksPerDegree) {
        if (!known(current, ticksPerDegree)) ticks = current;
        return ticks;
    }

    /** Remember the encoder count for straight ahead. */
    static synchronized void set(int forwardTicks) { ticks = forwardTicks; }

    static synchronized void forget() { ticks = null; }
}
