package org.firstinspires.ftc.teamcode.opmode;

import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_CLOCKWISE_LIMIT_DEGREES;
import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;

/** Calculates the turret angle and velocity from the current Pinpoint reading. */
final class TurretTracking {
    private static final double MIN_BEARING_RATE = 5;
    private static final double MAX_BEARING_RATE = 360;
    private static final double REVERSAL_LOOKAHEAD_SECONDS = 0.07;
    private static final double AIM_GAIN_PER_SECOND = 9;
    private static final double SHOT_ERROR_DEGREES = 6;
    // The turret already reached about 1,040 ticks/s at 52% in TeleOp. Leave some catch-up room.
    private static final double MAX_VELOCITY_TICKS_PER_SECOND = 1200;
    private static final double POSITION_CONTROL_MARGIN_TICKS = 55;
    private static final double SLOWDOWN_SECONDS = 0.12;
    private static final double BRAKING_BUFFER_TICKS = 25;

    private double bearing;
    private double bearingRate;

    void reset() {
        bearing = Double.NaN;
        bearingRate = 0;
    }

    void update(double degrees, double degreesPerSecond) {
        bearing = wrapBearing(degrees);
        double speed = Math.abs(degreesPerSecond);
        bearingRate = speed >= MIN_BEARING_RATE && speed <= MAX_BEARING_RATE ? degreesPerSecond : 0;
    }

    /** Bearing rate in deg/s from field-relative pivot velocity and chassis yaw in rad/s. */
    static double bearingRate(double dx, double dy, double vx, double vy, double omega) {
        return Math.toDegrees((dy * vx - dx * vy) / (dx * dx + dy * dy) - omega);
    }

    double bearing() { return bearing; }

    boolean mirroring() { return bearing > TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES; }

    boolean moving() { return bearingRate != 0; }

    double reflectedBearing() { return reflect(bearing); }

    double commandDegrees() { return reflect(bearing + REVERSAL_LOOKAHEAD_SECONDS * bearingRate); }

    double targetRate() {
        // Average across the upcoming reflection when the aim reaches a travel limit.
        return (commandDegrees() - reflectedBearing()) / REVERSAL_LOOKAHEAD_SECONDS;
    }

    double requestedVelocity(double actualDegrees) {
        return targetRate() + AIM_GAIN_PER_SECOND * (reflectedBearing() - actualDegrees);
    }

    /** Returns NaN within the end margin so the Hub finishes the move in position control. */
    static double limitedVelocity(double requested, double positionTicks, double ticksPerDegree) {
        if (requested == 0) return 0;
        boolean clockwise = Math.signum(requested) != Math.signum(ticksPerDegree);
        double limit = clockwise ? TURRET_CLOCKWISE_LIMIT_DEGREES : TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;
        double remaining = travelTicks(limit, ticksPerDegree) - Math.signum(requested) * positionTicks;
        if (remaining <= POSITION_CONTROL_MARGIN_TICKS) return Double.NaN;
        double max = Math.min(MAX_VELOCITY_TICKS_PER_SECOND, (remaining - BRAKING_BUFFER_TICKS) / SLOWDOWN_SECONDS);
        return Math.copySign(Math.min(Math.abs(requested), max), requested);
    }

    static double travelTicks(double limitDegrees, double ticksPerDegree) {
        return Math.floor(limitDegrees * Math.abs(ticksPerDegree));
    }

    static double limitedTickOffset(double degrees, double ticksPerDegree) {
        double cw = -Math.copySign(travelTicks(TURRET_CLOCKWISE_LIMIT_DEGREES, ticksPerDegree), ticksPerDegree);
        double ccw = Math.copySign(travelTicks(TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES, ticksPerDegree), ticksPerDegree);
        return Math.max(Math.min(cw, ccw), Math.min(Math.max(cw, ccw), Math.round(degrees * ticksPerDegree)));
    }

    private static double wrapBearing(double degrees) {
        double angle = Math.IEEEremainder(degrees, 360);
        return angle == 180 ? -180 : angle;
    }

    private static double reflect(double degrees) {
        double angle = wrapBearing(degrees);
        if (angle <= TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES) return angle;
        // Sweep back between the limits across the unreachable sector so the
        // command is continuous where the bearing re-enters the legal arc.
        double travel = TURRET_CLOCKWISE_LIMIT_DEGREES + TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;
        double fraction = (angle - TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES) / (360 - travel);
        return TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES - fraction * travel;
    }

    boolean blocksShooting(double actualDegrees) {
        return mirroring() || (moving() && outsideShotTolerance(bearing, actualDegrees));
    }

    static boolean outsideShotTolerance(double target, double actual) {
        return Math.abs(target - actual) > SHOT_ERROR_DEGREES;
    }
}
