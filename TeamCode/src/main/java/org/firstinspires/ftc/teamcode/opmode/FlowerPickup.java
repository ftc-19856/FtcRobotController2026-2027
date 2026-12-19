package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Final, intake-first approach. Distances are in inches along the intended approach axis. */
@Configurable
public final class FlowerPickup {
    public static double CREEP_POWER = 0.16;
    public static double CREEP_TIMEOUT_SECONDS = 2.0;
    public static double STALL_SECONDS = 0.18;
    public static double WIGGLE_UP_SECONDS = 0.30;
    public static double WIGGLE_DOWN_SECONDS = 0.35;

    static final double APPROACH_INCHES = 8;
    private static final double CONTACT_DISTANCE = HiveSideMap.FLOWER_RADIUS
            + RobotConfig.ROBOT_LENGTH_INCHES / 2;
    private static final double PROGRESS_INCHES = 0.15;

    enum Result { MOVING, CONTACT, LIMIT, TIMEOUT }

    // First flower on the alliance wall, second on the end wall.
    static Pose approach(boolean blue, int index) {
        double[] flower = HiveSideMap.BLUE_FLOWERS[index];
        double heading = index == 0 ? 0 : -Math.PI / 2;
        double distance = CONTACT_DISTANCE + APPROACH_INCHES;
        Pose point = new Pose(flower[0] - distance * Math.cos(heading),
                flower[1] - distance * Math.sin(heading), heading);
        return blue ? point : HiveGardenAuto.rotateAboutFieldCenter(point);
    }

    private final Pose approach;
    private final double startTime;
    private double lastProgress;
    private double lastMoveTime;

    FlowerPickup(Pose approach, Pose actualStart, double now) {
        this.approach = approach;
        startTime = lastMoveTime = now;
        lastProgress = progress(actualStart);
    }

    double progress(Pose pose) {
        return (pose.x() - approach.x()) * Math.cos(approach.heading())
                + (pose.y() - approach.y()) * Math.sin(approach.heading());
    }

    Result update(Pose pose, double now) {
        double inches = progress(pose);
        if (inches >= APPROACH_INCHES + 2.0) return Result.LIMIT;
        if (now - startTime >= CREEP_TIMEOUT_SECONDS) return Result.TIMEOUT;
        // Don't interpret startup lag or a stall far from the flower as contact.
        if (inches < APPROACH_INCHES - 3 || Math.abs(inches - lastProgress) >= PROGRESS_INCHES) {
            lastProgress = inches;
            lastMoveTime = now;
        } else if (now - lastMoveTime >= STALL_SECONDS) {
            return Result.CONTACT;
        }
        return Result.MOVING;
    }
}
