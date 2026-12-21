package org.firstinspires.ftc.teamcode.opmode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Strafe 12 inches left or right along the alliance wall into the LOADING ZONE.
 *
 * <p>Start up against the alliance wall, 12 inches from the parking spot: right of it on blue,
 * left of it on red, as seen from that alliance's driver station. Pick the alliance in INIT to
 * hand TeleOp a field position: the auto seeds Pinpoint at that spot and saves where it ends.
 * Without an alliance it moves relative to whatever Pinpoint reads and forgets the saved poses,
 * so TeleOp can't pick up a stale one from an earlier run (the 12-19 1:45 PM failure).
 */
@Autonomous(name = "Select Left or Right Strafe", group = "Competition")
public final class SelectStrafeAuto extends OpMode {
    private FlowerIntake flower;
    private static final double STRAFE_INCHES = 12;
    private static final double TIMEOUT_SECONDS = 5;

    // Middle of each LOADING ZONE along its wall, inches from the audience wall. The zones run
    // about 24-48 (blue) and 96-120 (red).
    private static final double BLUE_PARK_Y = 36, RED_PARK_Y = 108;

    enum Direction {
        LEFT(1), RIGHT(-1);

        final int sign;

        Direction(int sign) { this.sign = sign; }
    }

    private final ElapsedTime timer = new ElapsedTime();
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private FieldPoseMemory poseMemory;
    private Direction selected;
    private Boolean blue;
    private boolean driving;
    private String status;

    @Override
    public void init() {
        flower = FlowerIntake.raiseIfPresent(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.holdEnd.set(true);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        poseMemory = null;
        selected = null;
        blue = null;
        driving = false;
        status = "Press D-pad Left or Right before START.";
        showTelemetry();
    }

    @Override
    public void init_loop() {
        flower.update();
        if (gamepad1.dpad_left != gamepad1.dpad_right) {
            selected = gamepad1.dpad_left ? Direction.LEFT : Direction.RIGHT;
        }
        if (gamepad1.x != gamepad1.b) blue = gamepad1.x;
        if (gamepad1.y) blue = null;
        follower.update();
        showTelemetry();
    }

    /**
     * The start spot, or null until the alliance and direction are picked. On both alliances the
     * LOADING ZONE is toward the audience (-Y) from it, so the chosen direction gives the heading:
     * the front faces the field or the wall, whichever makes that strafe go toward the zone.
     */
    static Pose seededStart(Boolean blue, Direction direction) {
        if (blue == null || direction == null) return null;
        double fromWall = RobotConfig.ROBOT_LENGTH_INCHES / 2;
        return new Pose(blue ? HiveSideMap.FIELD - fromWall : fromWall,
                (blue ? BLUE_PARK_Y : RED_PARK_Y) + STRAFE_INCHES,
                direction == Direction.LEFT ? Math.PI : 0);
    }

    static boolean facesField(boolean blue, Direction direction) {
        return blue == (direction == Direction.LEFT);
    }

    /** End of a strafe of {@code inches} to the robot's left (negative: right), same heading. */
    static Pose strafeEnd(Pose start, double inches) {
        double heading = start.heading();
        return new Pose(start.x() - inches * Math.sin(heading),
                start.y() + inches * Math.cos(heading), heading);
    }

    @Override
    public void start() {
        Pose seed = seededStart(blue, selected);
        if (seed != null && pinpointReady()) {
            poseMemory = new FieldPoseMemory(hardwareMap, blue);
            poseMemory.startAuto(follower.localizer, seed);
        } else {
            FieldPoseMemory.forgetBoth(hardwareMap);
        }
        follower.update();
        Pose start = seed != null && poseMemory != null ? seed : follower.pose();
        if (selected == null) {
            status = "No direction selected.";
        } else if (!poseReady(start)) {
            status = "Pinpoint pose unavailable.";
        } else {
            double heading = start.heading();
            follower.follow(line(start, strafeEnd(start, selected.sign * STRAFE_INCHES)).constant(heading));
            timer.reset();
            driving = true;
            status = "Strafing " + selected;
        }
    }

    @Override
    public void loop() {
        flower.update();
        if (driving) {
            follower.update();
            if (poseMemory != null) poseMemory.record(follower.pose());
            if (!poseReady(follower.pose())) finish("Pinpoint pose unavailable.");
            else if (!follower.isBusy()) finish("Done.");
            else if (timer.seconds() >= TIMEOUT_SECONDS) finish("Strafe timed out.");
        }
        showTelemetry();
    }

    private boolean pinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private boolean poseReady(Pose pose) {
        return pinpointReady()
                && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading());
    }

    private void showTelemetry() {
        telemetry.addData("Auto", status);
        telemetry.addData("Direction", selected == null ? "None" : selected.name());
        telemetry.addData("Distance (in)", STRAFE_INCHES);
        telemetry.addData("Alliance", (blue == null ? "None" : blue ? "Blue" : "Red") + " (X blue, B red, Y none)");
        Pose seed = seededStart(blue, selected);
        if (seed != null) {
            telemetry.addData("Place robot", "Against the %s wall, center %.0f in from audience wall",
                    blue ? "blue" : "red", seed.y());
            telemetry.addData("Front must face", facesField(blue, selected) ? "THE FIELD" : "THE WALL");
        } else {
            telemetry.addLine("No field position for TeleOp. Pick alliance and direction.");
        }
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    private void finish(String reason) {
        driving = false;
        status = reason;
        follower.stop();
        follower.drivetrain.stop();
    }

    @Override
    public void stop() {
        if (follower != null) finish("Stopped.");
        if (poseMemory != null) poseMemory.finishAuto();
    }
}
