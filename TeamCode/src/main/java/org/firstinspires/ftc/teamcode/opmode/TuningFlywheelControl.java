package org.firstinspires.ftc.teamcode.opmode;

/** Flywheel speed estimates and feedback from the measured encoder speed. */
final class TuningFlywheelControl {
    static final double FULL_SPEED_TICKS_PER_SECOND = 2300;
    private static final double NECTAR_SPEED_MULTIPLIER = 1.25;
    private static final double PROPORTIONAL_GAIN = 0.7;
    private static final double INTEGRAL_GAIN = 1.2;
    private static final double SPIN_UP_TOLERANCE = 0.03;
    private static final double TELEOP_SPIN_UP_SECONDS = 1.0;

    private final double fullSpeed;
    private final double spinUpSeconds;
    private double remainingSpinUp;
    private double previousTarget;
    private double integral;

    TuningFlywheelControl(double fullSpeed) {
        // Keep the autonomous controller's existing, field-tuned response.
        this(fullSpeed, 0);
    }

    static TuningFlywheelControl forTeleOp(double fullSpeed) {
        return new TuningFlywheelControl(fullSpeed, TELEOP_SPIN_UP_SECONDS);
    }

    private TuningFlywheelControl(double fullSpeed, double spinUpSeconds) {
        this.fullSpeed = fullSpeed;
        this.spinUpSeconds = spinUpSeconds;
    }

    static double targetForMode(double pollenTarget, boolean nectar, double fullSpeed) {
        return Math.max(0, Math.min(fullSpeed,
                pollenTarget * (nectar ? NECTAR_SPEED_MULTIPLIER : 1)));
    }

    static double speedForDistance(double distance) {
        if (!Double.isFinite(distance)) return 1495;
        double inches = Math.max(35, Math.min(50, distance));
        // Shallower-shooter trials: 61% at 35 in, 63% at 41 in, 68% at 50 in.
        if (inches <= 41) return 1403 + (1449 - 1403) * (inches - 35) / 6;
        return (1449 + (1564 - 1449) * (inches - 41) / 9);
    }

    double power(double target, double actual, double seconds) {
        if (!(target > 0) || !Double.isFinite(target) || !Double.isFinite(actual)) {
            integral = 0;
            previousTarget = 0;
            remainingSpinUp = 0;
            return 0;
        }
        // Retain accumulated correction as a moving robot makes small target changes.
        if (previousTarget == 0 || Math.abs(target - previousTarget) > fullSpeed * 0.01) {
            integral = 0;
            remainingSpinUp = spinUpSeconds;
        }
        previousTarget = target;
        double speedError = target - Math.abs(actual);
        double error = speedError / fullSpeed;
        double base = target / fullSpeed + PROPORTIONAL_GAIN * error;
        double dt = Double.isFinite(seconds) ? Math.max(0, Math.min(0.1, seconds)) : 0;
        // During acceleration use feedforward and proportional feedback only. Once near
        // speed, keep integral feedback active through ball impacts. The timeout lets a
        // weaker battery get correction even if proportional feedback alone falls short.
        if (remainingSpinUp > 0 && Math.abs(speedError) > target * SPIN_UP_TOLERANCE) {
            remainingSpinUp -= dt;
            return Math.max(0, Math.min(1, base));
        }
        remainingSpinUp = 0;
        double nextIntegral = integral + INTEGRAL_GAIN * error * dt;
        double candidate = base + nextIntegral;
        // Stop accumulating error when the motor cannot apply any more correction.
        if ((candidate <= 1 || error < 0) && (candidate >= 0 || error > 0)) {
            integral = nextIntegral;
        }
        return Math.max(0, Math.min(1, base + integral));
    }
}
