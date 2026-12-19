package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.AllianceAutonomousPaths;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.RedAlliancePaths;

import java.util.List;

/** Shoot twice at the starting CELL, then shoot the second flower batch at the tipped CELL. */
public abstract class TwoFlowerAuto extends OpMode {
    private enum Phase { INIT, AIM, FEED, APPROACH, LOWER, CREEP, UP, DOWN, BACK_OUT, PARK, DONE }
    private static final double WALL_EXIT_INCHES = 8;

    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private FieldPoseMemory poseMemory;
    private GoBildaPinpointDriver pinpoint;
    private DcMotor intake;
    private FlowerIntake flower;
    private AutoShooter shooter;
    private ShooterSize size;
    private HiveSideMap map;
    private Pose start, park, approach, goal;
    private FlowerPickup pickup;
    private Phase phase;
    private int flowerIndex;
    private double phaseStart;
    private boolean previousBrakeMode;
    private String status;

    protected abstract boolean isBlue();

    // Pinpoint tracks the center. Square the back against the end wall, centered on the CELL.
    static Pose wallStart(boolean blue) {
        double halfLength = RobotConfig.ROBOT_LENGTH_INCHES / 2;
        return blue
                ? new Pose(HiveGardenAuto.BLUE_HIVE_X, HiveSideMap.FIELD - halfLength, -Math.PI / 2)
                : new Pose(HiveGardenAuto.RED_HIVE_X, halfLength, Math.PI / 2);
    }

    // Keep the fixed turret aimed at the original CELL until the second pickup.
    static Pose shotPose(boolean blue, int flowersCollected) {
        Pose shot = blue ? new BlueAlliancePaths().shooting : new RedAlliancePaths().shooting;
        double x = blue ? HiveGardenAuto.BLUE_HIVE_X : HiveGardenAuto.RED_HIVE_X;
        double y = blue ? HiveGardenAuto.BLUE_UP_CELL_Y : HiveGardenAuto.RED_UP_CELL_Y;
        double otherY = blue ? HiveGardenAuto.BLUE_OTHER_CELL_Y : HiveGardenAuto.RED_OTHER_CELL_Y;
        Pose aimed = new Pose(shot.x(), shot.y(), Math.atan2(y - shot.y(), x - shot.x()));
        return flowersCollected == 2 ? HiveGardenAuto.otherSidePose(aimed, x, y, otherY) : aimed;
    }

    // Move diagonally away from the wall and midline without turning until the corners clear.
    static Pose wallExit(boolean blue) {
        Pose wall = wallStart(blue);
        double y = wall.y() + (blue ? -WALL_EXIT_INCHES : WALL_EXIT_INCHES);
        return new Pose(shotPose(blue, 0).x(), y, wall.heading());
    }

    // At the Blue wall the square robot fits with 2 inches to spare, but cannot turn in
    // place. Check its actual projected width here. Elsewhere keep the full turning radius.
    static boolean clearAtWall(boolean blue, Pose pose) {
        double fromWall = blue ? HiveSideMap.FIELD - pose.y() : pose.y();
        if (fromWall < 0 || fromWall > RobotConfig.ROBOT_LENGTH_INCHES / 2 + WALL_EXIT_INCHES) {
            return false;
        }
        double halfSpan = (RobotConfig.ROBOT_LENGTH_INCHES * Math.abs(Math.cos(pose.heading()))
                + RobotConfig.ROBOT_WIDTH_INCHES * Math.abs(Math.sin(pose.heading()))) / 2;
        double toMidline = blue ? pose.x() - HiveSideMap.MIDLINE : HiveSideMap.MIDLINE - pose.x();
        return toMidline >= halfSpan + HiveGardenTuning.MIDLINE_CLEARANCE;
    }

    private boolean onOurSide(Pose pose) {
        return map.onOurSide(pose.x())
                || (phase == Phase.AIM && flowerIndex == 0 && clearAtWall(isBlue(), pose));
    }

    @Override public final void init() {
        flower = new FlowerIntake(hardwareMap.get(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO));
        map = new HiveSideMap(isBlue());
        start = wallStart(isBlue());
        AllianceAutonomousPaths paths = isBlue() ? new BlueAlliancePaths() : new RedAlliancePaths();
        park = paths.park;
        previousBrakeMode = Constants.drivetrainConfig.manualBrakeMode.get();
        Constants.drivetrainConfig.manualBrakeMode.set(true);
        follower = Constants.create(hardwareMap);
        poseMemory = new FieldPoseMemory(hardwareMap, isBlue());
        follower.holdEnd.set(true);
        follower.setPose(start);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        intake = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR);
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter = new AutoShooter(hardwareMap, PollenShotSpeed.forAutoShooter());
        size = new ShooterSize(hardwareMap);
        flowerIndex = 0;
        phase = Phase.INIT;
        status = "Back against end wall, turret straight ahead";
        showTelemetry();
    }

    @Override public final void init_loop() {
        flower.update();
        follower.update();
        showTelemetry();
    }

    @Override public final void start() {
        clock.reset();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            finish("Pinpoint not ready");
            return;
        }
        poseMemory.startAuto(follower.localizer, start);
        flower.setUp(true);
        shooter.start(true, 0);
        size.set(false);
        aim();
    }

    @Override public final void loop() {
        flower.update();
        if (phase != Phase.DONE) {
            follower.update();
            poseMemory.record(follower.pose());
            Pose pose = follower.pose();
            if (clock.seconds() >= HiveGardenAuto.AUTO_LIMIT_SECONDS) {
                finish("30 second stop");
            } else if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY
                    || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                    || !Double.isFinite(pose.heading()) || !onOurSide(pose)) {
                finish("Check odometry or side boundary");
            } else {
                update(pose);
                shooter.update();
            }
        }
        showTelemetry();
    }

    private void update(Pose pose) {
        double now = clock.seconds();
        double elapsed = now - phaseStart;
        // Leave the flower straight back before allowing a turn toward park.
        if (now >= HiveGardenTuning.PARK_START_SECONDS && phase != Phase.PARK
                && phase != Phase.BACK_OUT) {
            if (phase == Phase.CREEP || phase == Phase.UP || phase == Phase.DOWN) {
                stopDrive();
                intake.setPower(0);
                flower.setUp(true);
                drive(Phase.BACK_OUT, approach);
            } else {
                park();
            }
            return;
        }
        switch (phase) {
            case AIM:
                if (arrived(pose) && elapsed >= HiveGardenTuning.SPIN_UP_SECONDS) {
                    shooter.openBlocker();
                    intake.setPower(1);
                    enter(Phase.FEED);
                } else if (elapsed >= 6) {
                    status = "Aim timeout";
                    park();
                }
                break;
            case FEED:
                if (elapsed < HiveGardenTuning.FEED_SECONDS) break;
                if (flowerIndex == 2) {
                    park();
                } else {
                    // Clear a ball stuck in the turret while travelling with the arm up.
                    shooter.finishShooting();
                    flower.setUp(true);
                    intake.setPower(-1);
                    status = "Outtake to flower " + (flowerIndex + 1);
                    approach = FlowerPickup.approach(isBlue(), flowerIndex);
                    drive(Phase.APPROACH, approach);
                }
                break;
            case APPROACH:
                if (arrived(pose)) {
                    intake.setPower(0);
                    flower.setUp(false);
                    status = "Lowering for flower " + (flowerIndex + 1);
                    enter(Phase.LOWER);
                } else if (elapsed >= 4) {
                    status = "Approach timeout";
                    park();
                }
                break;
            case LOWER:
                if (elapsed < FlowerPickup.WIGGLE_DOWN_SECONDS) break;
                intake.setPower(1);
                status = "Collecting flower " + (flowerIndex + 1);
                pickup = new FlowerPickup(approach, pose, now);
                follower.manual(Math.max(0, Math.min(0.25, FlowerPickup.CREEP_POWER)), 0, 0);
                enter(Phase.CREEP);
                break;
            case CREEP:
                FlowerPickup.Result result = pickup.update(pose, now);
                if (result == FlowerPickup.Result.MOVING) break;
                stopDrive();
                status = "Flower " + (flowerIndex + 1) + ": " + result;
                if (result == FlowerPickup.Result.CONTACT) {
                    flower.setUp(true);
                    enter(Phase.UP);
                } else {
                    // No confirmed contact. Don't push harder or wiggle in free space.
                    drive(Phase.BACK_OUT, approach);
                }
                break;
            case UP:
                if (elapsed >= FlowerPickup.WIGGLE_UP_SECONDS) {
                    flower.setUp(false);
                    enter(Phase.DOWN);
                }
                break;
            case DOWN:
                if (elapsed >= FlowerPickup.WIGGLE_DOWN_SECONDS) {
                    drive(Phase.BACK_OUT, approach);
                }
                break;
            case BACK_OUT:
                if (arrived(pose)) {
                    if (now >= HiveGardenTuning.PARK_START_SECONDS) {
                        park();
                    } else {
                        intake.setPower(0);
                        flower.setUp(true);
                        flowerIndex++;
                        aim();
                    }
                } else if (elapsed >= 2) {
                    finish("Could not back away from flower");
                }
                break;
            case PARK:
                if (arrived(pose)) finish("Parked");
                break;
            default:
                break;
        }
    }

    private void enter(Phase next) {
        phase = next;
        phaseStart = clock.seconds();
    }

    private void aim() {
        status = flowerIndex == 2 ? "Tipped cell" : "Starting cell";
        shooter.spinUp();
        drive(Phase.AIM, shotPose(isBlue(), flowerIndex));
    }

    private void drive(Phase next, Pose target) {
        boolean fromWall = phase == Phase.INIT;
        Pose current = fromWall ? start : follower.pose();
        goal = target;
        enter(next);
        if (Math.hypot(current.x() - target.x(), current.y() - target.y()) < 0.5) {
            follower.hold(target);
            return;
        }
        List<Pose> points = map.route(fromWall ? wallExit(isBlue()) : current, target);
        if (points == null) {
            finish("No route to " + next);
            return;
        }
        if (fromWall) points.add(0, current);
        follower.follow(HiveGardenAuto.pathThrough(points));
    }

    private boolean arrived(Pose pose) {
        return !follower.isBusy() && Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()) <= 1.5
                && Math.abs(HiveGardenAuto.normalize(pose.heading() - goal.heading())) <= Math.toRadians(4);
    }

    private void park() {
        intake.setPower(0);
        shooter.finishShooting();
        flower.setUp(true);
        drive(Phase.PARK, park);
    }

    private void stopDrive() {
        follower.stop();
        follower.drivetrain.stop();
    }

    private void finish(String reason) {
        status = reason;
        phase = Phase.DONE;
        stop();
    }

    @Override public final void stop() {
        if (follower != null) stopDrive();
        Constants.drivetrainConfig.manualBrakeMode.set(previousBrakeMode);
        if (intake != null) intake.setPower(0);
        if (shooter != null) {
            shooter.finishShooting();
            shooter.stop();
        }
        if (flower != null && phase != Phase.INIT) flower.setUp(true);
        if (poseMemory != null) poseMemory.finishAuto();
    }

    private void showTelemetry() {
        telemetry.addData("Phase", phase);
        telemetry.addData("Status", status);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        if (phase == Phase.INIT) {
            telemetry.addData("Start X / Y / deg", "%.1f / %.1f / %.1f",
                    start.x(), start.y(), (Math.toDegrees(start.heading()) + 360) % 360);
            telemetry.addData("Shot target (ticks/s)", "%.0f", shooter.baseTarget());
        }
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Seconds", "%.2f", clock.seconds());
        if (phase == Phase.CREEP) {
            telemetry.addData("Forward (in)", "%.2f", pickup.progress(follower.pose()));
        }
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }
}
