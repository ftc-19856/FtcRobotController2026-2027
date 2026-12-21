package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.math.Pose;

/**
 * Cancels Pinpoint heading creep while the robot is parked. On 12-21 the heading crept about 2
 * degrees a minute with the shooter running and the robot still, and the turret followed it.
 *
 * <p>Turning the robot rolls the dead wheels, about 53 and 59 ticks per degree. If neither has
 * rolled, a slow heading change is false. A faster one is kept: pivoting about the point where the
 * two pods' axes cross, near the back left wheel, turns the robot without rolling either.
 */
final class ParkedHeading {
    /** About 0.1 degree of turning, or 0.01 in of travel. */
    static final int PARKED_TICKS = 6;
    /** Must be well past what PARKED_TICKS allows, or part of a real slow turn would be erased. */
    static final double CORRECT_DEGREES = 0.2;
    static final double NEAR_DEGREES = 0.1;
    /** Creep takes about 3 s to go from NEAR to CORRECT. Quicker than this, the robot really turned. */
    static final double MIN_CREEP_SECONDS = 1;

    private Pose anchor;
    private int anchorX;
    private int anchorY;
    private double nearTime; // Last time the heading was within NEAR_DEGREES of the anchor.
    private double cancelledDegrees;

    /** Forget where the robot was parked, e.g. when the reading isn't trusted. */
    void clear() { anchor = null; }

    /** The pose Pinpoint should be set back to, or null to leave the reading alone. */
    Pose update(int encoderX, int encoderY, Pose reading, double now) {
        if (anchor == null || Math.abs((long) encoderX - anchorX) > PARKED_TICKS
                || Math.abs((long) encoderY - anchorY) > PARKED_TICKS) {
            park(encoderX, encoderY, reading, now);
            return null;
        }
        double change = Math.toDegrees(
                Math.IEEEremainder(reading.heading() - anchor.heading(), 2 * Math.PI));
        if (Math.abs(change) < NEAR_DEGREES) nearTime = now;
        if (Math.abs(change) < CORRECT_DEGREES) return null;
        if (now - nearTime < MIN_CREEP_SECONDS) {
            park(encoderX, encoderY, reading, now);
            return null;
        }
        cancelledDegrees += change;
        nearTime = now;
        return anchor;
    }

    /** Total creep removed this run, counterclockwise positive. */
    double cancelledDegrees() { return cancelledDegrees; }

    private void park(int encoderX, int encoderY, Pose reading, double now) {
        anchor = reading;
        anchorX = encoderX;
        anchorY = encoderY;
        nearTime = now;
    }
}
