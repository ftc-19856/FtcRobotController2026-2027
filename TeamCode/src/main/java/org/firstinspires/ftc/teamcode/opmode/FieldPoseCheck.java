package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.math.Pose;

/**
 * Decides whether TeleOp may use Pinpoint's reading as a field position. READY alone isn't
 * enough: on 12-19 a READY Pinpoint reported Y = 145 to 178 in on a 144 in field, and turret
 * aim and shot speed used it.
 *
 * <ul>
 * <li>TRUSTED: READY, inside the field, and reachable from the last accepted pose at the
 * robot's top speed in the time since. Pinpoint keeps integrating through I2C read failures,
 * so a reading after a dropout is judged against the time since the last accepted one.</li>
 * <li>PAUSED: Pinpoint not READY. The last accepted pose stands in for {@link #HOLD_SECONDS},
 * then there is no field position until a good reading comes back.</li>
 * <li>SUSPECT: a READY reading outside the field or out of reach. The last accepted pose
 * stands in, and if no good reading returns within {@link #HOLD_SECONDS} the field reference
 * is LOST.</li>
 * <li>LOST: latched. A Pinpoint reset reads near (0, 0); 12-19 1:01 PM showed a jump to
 * 118 in from the hive, about (0, 0). Only {@link #reset} with a known pose clears it.</li>
 * </ul>
 */
final class FieldPoseCheck {
    enum State { NONE, TRUSTED, PAUSED, SUSPECT, LOST }

    /** Faster than this drivetrain can go (about 67 in/s free speed). */
    static final double MAX_SPEED_INCHES_PER_SECOND = 100;
    static final double MAX_TURN_DEGREES_PER_SECOND = 720;
    static final double POSITION_SLACK_INCHES = 2;
    static final double HEADING_SLACK_DEGREES = 10;
    static final double HOLD_SECONDS = 0.5;

    private State state = State.NONE;
    private Pose accepted;
    private double acceptedTime;
    private String reason = "No field position yet";

    /** Start (or restart) from a known pose, e.g. the pose selected at START. */
    void reset(Pose known, double now) {
        accepted = known;
        acceptedTime = now;
        state = State.TRUSTED;
        reason = "Started from a known pose";
    }

    /** Clear everything; nothing is trusted until {@link #reset}. */
    void clear() {
        state = State.NONE;
        accepted = null;
        reason = "No field position yet";
    }

    State update(boolean ready, Pose reading, double now) {
        if (state == State.NONE || state == State.LOST) return state;
        double elapsed = Math.max(0, now - acceptedTime);
        if (!ready) {
            state = State.PAUSED;
            reason = "Pinpoint not ready";
            return state;
        }
        String problem = problem(accepted, reading, elapsed);
        if (problem == null) {
            accepted = reading;
            acceptedTime = now;
            state = State.TRUSTED;
            reason = "OK";
        } else if (elapsed > HOLD_SECONDS) {
            state = State.LOST;
            reason = problem;
        } else {
            state = State.SUSPECT;
            reason = problem;
        }
        return state;
    }

    /** Why the reading can't follow the last accepted pose, or null if it can. */
    static String problem(Pose last, Pose reading, double seconds) {
        if (!FieldPoseMemory.valid(reading)) {
            return reading == null ? "No reading" : String.format(java.util.Locale.US,
                    "Outside the field (%.1f, %.1f)", reading.x(), reading.y());
        }
        double moved = Math.hypot(reading.x() - last.x(), reading.y() - last.y());
        if (moved > MAX_SPEED_INCHES_PER_SECOND * seconds + POSITION_SLACK_INCHES) {
            return String.format(java.util.Locale.US, "Jumped %.1f in in %.2f s", moved, seconds);
        }
        double turned = Math.abs(Math.toDegrees(
                Math.IEEEremainder(reading.heading() - last.heading(), 2 * Math.PI)));
        if (turned > MAX_TURN_DEGREES_PER_SECOND * seconds + HEADING_SLACK_DEGREES) {
            return String.format(java.util.Locale.US, "Turned %.0f deg in %.2f s", turned, seconds);
        }
        return null;
    }

    State state() { return state; }

    String reason() { return reason; }

    /**
     * The pose aim, shot speed and field-centric drive may use: the live reading when TRUSTED,
     * the last accepted pose for a short PAUSED or SUSPECT gap, otherwise null.
     */
    Pose usable(Pose reading, double now) {
        switch (state) {
            case TRUSTED: return reading;
            case PAUSED:
            case SUSPECT: return now - acceptedTime <= HOLD_SECONDS ? accepted : null;
            default: return null;
        }
    }

    /** Only fresh, accepted readings may be saved for the next OpMode. */
    boolean mayRecord() { return state == State.TRUSTED; }
}
