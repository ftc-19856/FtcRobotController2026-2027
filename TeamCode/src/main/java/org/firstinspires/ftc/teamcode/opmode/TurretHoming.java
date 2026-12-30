package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.Consumer;

import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_CLOCKWISE_LIMIT_DEGREES;
import static org.firstinspires.ftc.teamcode.RobotConfig.TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;

/** Finds the mechanical stop at low power and calibrates the straight-ahead encoder count. */
final class TurretHoming {
    private static final double SEEK_POWER = 0.32;
    private static final double CONFIRM_POWER = 0.38;
    private static final double CONFIRM_SECONDS = 0.12;
    private static final double RETURN_POWER = 0.29;
    private static final double STALL_SECONDS = 0.20;
    private static final double SEEK_TIMEOUT_SECONDS = 5.0;
    private static final double BACK_OFF_DEGREES = 10.0;
    private static final double STOP_REPEAT_TOLERANCE_DEGREES = 3.0;
    private static final double SEEK_TRAVEL_MARGIN_DEGREES = 25.0;
    private static final int MOVEMENT_TICKS = 2;
    private static final int TARGET_TOLERANCE_TICKS = 6;

    enum State { IDLE, SEEKING, BACKING_OFF, VERIFYING, CENTERING, READY, FAILED }

    private final DcMotor motor;
    private final double standoffDegrees;
    private final Consumer<String> log;
    private State state = State.IDLE;
    private String failure = "";
    private double ticksPerDegree;
    private int direction;
    private int startTicks;
    private int lastMotionTicks;
    private double phaseStart;
    private double lastMotionTime;
    private double confirmStart;
    private int confirmTicks;
    private double withinTargetSince;
    private int firstStopTicks;
    private int forwardTicks;
    private int targetTicks;

    TurretHoming(DcMotor motor, double standoffDegrees) {
        this(motor, standoffDegrees, message -> RobotLog.ii("TurretHome", message));
    }

    TurretHoming(DcMotor motor, double standoffDegrees, Consumer<String> log) {
        this.motor = motor;
        this.standoffDegrees = standoffDegrees;
        this.log = log;
    }

    void start(double now, double countsPerDegree) {
        if (active()) return;
        ticksPerDegree = countsPerDegree;
        if (motor == null) {
            fail("Turret motor missing");
        } else if (!Double.isFinite(ticksPerDegree) || Math.abs(ticksPerDegree) < 1) {
            fail("Invalid turret encoder scale");
        } else if (Math.abs(standoffDegrees) <= 90 || Math.abs(standoffDegrees) > 110) {
            fail("Set the direction of the standoff");
        } else {
            direction = standoffDegrees * ticksPerDegree > 0 ? 1 : -1;
            failure = "";
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            seek(State.SEEKING, now);
        }
    }

    void update(double now) {
        update(now, false);
    }

    /** When live aim is available, hand over as soon as the standoff is verified. */
    void update(double now, boolean handOffToAim) {
        if (!active()) return;
        int current = motor.getCurrentPosition();
        if (state == State.SEEKING || state == State.VERIFYING) {
            updateSeek(current, now, handOffToAim);
        } else {
            updatePosition(current, now);
        }
    }

    private void seek(State next, double now) {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        phaseStart = lastMotionTime = now;
        confirmStart = Double.NaN;
        startTicks = lastMotionTicks = motor.getCurrentPosition();
        state = next;
        motor.setPower(direction * SEEK_POWER);
        log.accept(state + " from " + startTicks + " ticks, power " + direction * SEEK_POWER);
    }

    private void updateSeek(int current, double now, boolean handOffToAim) {
        boolean first = state == State.SEEKING;
        double travel = direction * (current - (double) startTicks);
        double oppositeLimit = standoffDegrees > 0
                ? TURRET_CLOCKWISE_LIMIT_DEGREES : TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES;
        double limit = first ? oppositeLimit + Math.abs(standoffDegrees) + SEEK_TRAVEL_MARGIN_DEGREES
                : BACK_OFF_DEGREES + 5;
        if (travel < -TARGET_TOLERANCE_TICKS) {
            fail("Turret moved the wrong way");
            return;
        }
        if (travel > limit * Math.abs(ticksPerDegree)) {
            fail("Travel limit before finding standoff");
            return;
        }
        if (now - phaseStart >= (first ? SEEK_TIMEOUT_SECONDS : 1.5)) {
            fail("Timed out seeking standoff");
            return;
        }
        if (Double.isNaN(confirmStart)) {
            if (direction * (current - (double) lastMotionTicks) >= MOVEMENT_TICKS) {
                lastMotionTicks = current;
                lastMotionTime = now;
            }
            if (now - lastMotionTime < STALL_SECONDS) return;
            // A pause at seek power can be friction. Apply a brief higher-power check.
            confirmStart = now;
            confirmTicks = current;
            motor.setPower(direction * CONFIRM_POWER);
            log.accept(state + " paused at " + current + " ticks, checking for contact");
            return;
        }
        if (direction * (current - (double) confirmTicks) >= MOVEMENT_TICKS) {
            confirmStart = Double.NaN;
            lastMotionTime = now;
            lastMotionTicks = current;
            motor.setPower(direction * SEEK_POWER);
            log.accept(state + " moved to " + current + " ticks during contact check");
            return;
        }
        if (now - confirmStart < CONFIRM_SECONDS) return;

        motor.setPower(0);
        if (first) {
            // Prove the encoder can move away from the stop, even when INIT starts against it.
            firstStopTicks = current;
            moveTo(State.BACKING_OFF, current - direction * ticksFor(BACK_OFF_DEGREES), now);
        } else if (Math.abs(current - (double) firstStopTicks) > ticksFor(STOP_REPEAT_TOLERANCE_DEGREES)) {
            fail("Standoff did not repeat");
        } else {
            forwardTicks = current - (int) Math.round(standoffDegrees * ticksPerDegree);
            if (handOffToAim) finishHome(current);
            else moveTo(State.CENTERING, forwardTicks, now);
        }
    }

    private int ticksFor(double degrees) {
        return (int) Math.round(degrees * Math.abs(ticksPerDegree));
    }

    private void moveTo(State next, int target, double now) {
        phaseStart = now;
        withinTargetSince = Double.NaN;
        targetTicks = target;
        state = next;
        motor.setTargetPosition(target);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(RETURN_POWER);
        log.accept(state + " from " + motor.getCurrentPosition() + " to " + targetTicks + " ticks");
    }

    private void updatePosition(int current, double now) {
        boolean backingOff = state == State.BACKING_OFF;
        if (now - phaseStart >= (backingOff ? 1.25 : 3.5)) {
            fail(backingOff ? "Turret could not back off the standoff" : "Turret did not return to center");
            return;
        }
        if (Math.abs(current - (double) targetTicks) > TARGET_TOLERANCE_TICKS) {
            withinTargetSince = Double.NaN;
            return;
        }
        if (Double.isNaN(withinTargetSince)) withinTargetSince = now;
        if (now - withinTargetSince < 0.06) return;
        if (backingOff) {
            seek(State.VERIFYING, now);
        } else {
            motor.setPower(0);
            finishHome(current);
        }
    }

    private void finishHome(int current) {
        TurretZero.set(forwardTicks);
        state = State.READY;
        log.accept("READY center " + forwardTicks + " ticks, actual " + current
                + ", standoff " + (forwardTicks + Math.round(standoffDegrees * ticksPerDegree)));
    }

    private void fail(String reason) {
        if (motor != null) motor.setPower(0);
        failure = reason;
        log.accept("FAILED in " + state + (motor == null ? "" : " at " + motor.getCurrentPosition()
                + " ticks, target " + targetDescription()) + ". " + reason);
        state = State.FAILED;
    }

    void cancel() {
        if (active()) fail("Homing interrupted");
    }

    State state() { return state; }
    boolean active() {
        return state != State.IDLE && state != State.READY && state != State.FAILED;
    }
    boolean blocksShooting() { return active() || state == State.FAILED; }

    String targetDescription() {
        return state == State.BACKING_OFF || state == State.CENTERING ? Integer.toString(targetTicks) : "none";
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret home", state == State.FAILED ? "Failed. " + failure : state.toString());
        if (state == State.READY) telemetry.addData("Turret center (ticks)", forwardTicks);
    }
}
