package org.firstinspires.ftc.teamcode.opmode;

import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_CLOCKWISE_LIMIT_DEGREES;
import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;

/**
 * The turret encoder reading that means straight ahead, kept between OpModes. TeleOp always aims,
 * so the turret is usually turned when it stops; taking its angle at the next START as straight
 * ahead would throw off every shot by that angle.
 *
 * <p>In memory on purpose: the encoder count and this value are both lost at power off.
 */
final class TurretZero {
    private static final double TRAVEL_MARGIN_DEGREES = 20;

    private static Integer ticks;

    private TurretZero() { }

    static synchronized boolean known(int current, double ticksPerDegree) {
        if (ticks == null || !Double.isFinite(ticksPerDegree) || ticksPerDegree == 0) return false;
        double degrees = ((double) current - ticks) / ticksPerDegree;
        return degrees >= -TURRET_CLOCKWISE_LIMIT_DEGREES - TRAVEL_MARGIN_DEGREES
                && degrees <= TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES + TRAVEL_MARGIN_DEGREES;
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
