package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.RedAlliancePaths;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Shoot the preloads, collect and shoot each flower, then park. */
public abstract class TwoFlowerAuto extends TurretHomingAuto {
    private enum Phase {
        INIT, AIM, FEED, CHECK_HIVE, CLEAR_BALL, LOWER, APPROACH, SHIFT, CREEP, UP, DOWN, BACK_OUT, PARK, DONE
    }
    private static final String TAG = "TwoFlowerAuto";
    private static final double WALL_EXIT_INCHES = 8;
    private static final double HIVE_READ_TIMEOUT = 1;
    private static final double MAX_TAG_FRAME_AGE_MS = 150;
    private static final double APPROACH_TIMEOUT = 4;
    private static final double BLUE_SECOND_APPROACH_TIMEOUT = 7;
    private static final double SHIFT_TIMEOUT = 2;
    // Front-right axle offsets from robot center, measured from the team's Main Robot CAD.
    private static final double FRONT_WHEEL_FORWARD = 5.72;
    private static final double RIGHT_WHEEL_OFFSET = 8.13;
    private static final double ZONE_DEPTH = 12;
    private static final double BLUE_ZONE_FAR_Y = 25;

    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private FieldPoseMemory poseMemory;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    private DcMotor intake;
    private FlowerIntake flower;
    private AutoShooter shooter;
    private ShooterSize size;
    private HiveSideMap map;
    private Pose start, park, staging, approach, goal;
    private FlowerPickup pickup;
    private Phase phase;
    private int flowerIndex;
    private boolean blueHiveTipped;
    private boolean checkingOppositeSide;
    private int hiveFrames, blueTagFrames;
    private double lastTagFrame;
    private List<Integer> lastTagIds;
    private double phaseStart;
    private boolean previousBrakeMode;
    private String status;
    private String parkingReason;

    protected abstract boolean isBlue();

    // Pinpoint tracks the center. Square the back against the end wall, centered on the CELL.
    static Pose wallStart(boolean blue) {
        double halfLength = RobotConfig.ROBOT_LENGTH_INCHES / 2;
        return blue
                ? new Pose(HiveGardenAuto.BLUE_HIVE_X, HiveSideMap.FIELD - halfLength, -Math.PI / 2)
                : new Pose(HiveGardenAuto.RED_HIVE_X, halfLength, Math.PI / 2);
    }

    // Index 2 selects the pose for the opposite CELL.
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

    static HiveGardenAuto.HiveCheck hiveViewDecision(int frames, int tagFrames) {
        HiveGardenAuto.HiveCheck result = HiveGardenAuto.decide(frames, tagFrames);
        return result == HiveGardenAuto.HiveCheck.TIPPED && tagFrames > 0
                ? HiveGardenAuto.HiveCheck.NO_DECISION : result;
    }

    static boolean oppositeShotAfterCheck(boolean checkedOppositeSide, HiveGardenAuto.HiveCheck check) {
        return check == HiveGardenAuto.HiveCheck.TIPPED ? !checkedOppositeSide : checkedOppositeSide;
    }

    // Blue faces +Y at the far end of the loading zone. Only the front-right wheel
    // enters, halfway across the zone and five inches past its end tape. Red mirrors it.
    static Pose parkPose(boolean blue) {
        Pose bluePark = new Pose(HiveSideMap.FIELD - ZONE_DEPTH / 2 - RIGHT_WHEEL_OFFSET,
                BLUE_ZONE_FAR_Y + 5 - FRONT_WHEEL_FORWARD, Math.PI / 2);
        return blue ? bluePark : HiveGardenAuto.rotateAboutFieldCenter(bluePark);
    }

    // Finish turning well clear of the second flower, then back into the calibrated shot.
    static Pose blueFinalTurn() {
        return new Pose(90, 27, shotPose(true, 2).heading());
    }

    // At the Blue wall the square robot fits with 2 inches to spare, but cannot turn in
    // place. Check its actual projected width here. Elsewhere keep the full turning radius.
    static boolean clearAtWall(boolean blue, Pose pose) {
        double fromWall = blue ? HiveSideMap.FIELD - pose.y() : pose.y();
        if (fromWall < 0 || fromWall > RobotConfig.ROBOT_LENGTH_INCHES / 2 + WALL_EXIT_INCHES) {
            return false;
        }
        return footprintOnSide(blue, pose);
    }

    private static boolean footprintOnSide(boolean blue, Pose pose) {
        double halfSpan = (RobotConfig.ROBOT_LENGTH_INCHES * Math.abs(Math.cos(pose.heading()))
                + RobotConfig.ROBOT_WIDTH_INCHES * Math.abs(Math.sin(pose.heading()))) / 2;
        double toMidline = blue ? pose.x() - HiveSideMap.MIDLINE : HiveSideMap.MIDLINE - pose.x();
        return toMidline >= halfSpan + HiveGardenTuning.MIDLINE_CLEARANCE;
    }

    // The corrected pickup is too close to the line to turn. Only allow a square,
    // end-wall-facing robot here, with the same physical clearance as at the start.
    static boolean clearAtSecondFlower(Pose pose, Pose approach) {
        return pose.y() >= RobotConfig.ROBOT_LENGTH_INCHES / 2 && pose.y() <= approach.y() + 2
                && Math.abs(HiveGardenAuto.normalize(pose.heading() - approach.heading())) <= Math.toRadians(8)
                && footprintOnSide(true, pose);
    }

    private boolean shiftedPickup() {
        return isBlue() && flowerIndex == 1 && approach != null && approach.x() < staging.x();
    }

    private boolean onOurSide(Pose pose) {
        return map.onOurSide(pose.x())
                || (phase == Phase.AIM && flowerIndex == 0 && clearAtWall(isBlue(), pose))
                || (shiftedPickup() && clearAtSecondFlower(pose, approach));
    }

    @Override protected final void initAuto() {
        flower = new FlowerIntake(hardwareMap.get(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO));
        map = new HiveSideMap(isBlue());
        start = wallStart(isBlue());
        park = parkPose(isBlue());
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
        limelight = isBlue() ? hardwareMap.tryGet(Limelight3A.class, RobotConfig.LIMELIGHT) : null;
        if (limelight != null) {
            limelight.pipelineSwitch(HiveGardenAuto.HIVE_PIPELINE_INDEX);
            limelight.start();
            tuneCamera(limelight, HiveGardenAuto.HIVE_PIPELINE_INDEX, HiveGardenAuto.HIVE_PIPELINE_INDEX);
        }
        blueHiveTipped = false;
        checkingOppositeSide = false;
        hiveFrames = blueTagFrames = 0;
        lastTagIds = new ArrayList<>();
        flowerIndex = 0;
        goal = staging = approach = null;
        phase = Phase.INIT;
        status = "Back against end wall. Wait for turret home READY.";
        parkingReason = "";
        showTelemetry();
    }

    @Override protected final void initAutoLoop() {
        flower.update();
        follower.update();
        showTelemetry();
    }

    @Override protected final void startAuto() {
        clock.reset();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            FieldPoseMemory.forgetBoth(); // The robot is on its start mark, not the saved pose.
            finish("Pinpoint not ready");
            return;
        }
        poseMemory.startAuto(follower.localizer, start);
        if (!turretCentered()) {
            finish("Turret homing incomplete. Restart INIT and wait for READY.");
            return;
        }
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
                parkingReason = "Time cutoff during flower pickup";
                stopDrive();
                intake.setPower(0);
                flower.setUp(true);
                drive(Phase.BACK_OUT, staging);
            } else {
                park("Time cutoff during " + phase);
            }
            return;
        }
        switch (phase) {
            case AIM:
                boolean aimed = arrived(pose);
                boolean ready = flowerIndex == 0 ? shooter.readyToFeed(now)
                        : elapsed >= HiveGardenTuning.SPIN_UP_SECONDS;
                if (aimed && ready) {
                    status = shotCell();
                    shooter.openBlocker();
                    intake.setPower(1);
                    enter(Phase.FEED);
                } else if (elapsed >= 6) {
                    status = aimed ? "Shooter speed timeout" : "Aim timeout";
                    park(status);
                } else if (aimed && !ready) {
                    status = "Waiting for shooter speed";
                }
                break;
            case FEED:
                if (elapsed < HiveGardenTuning.FEED_SECONDS) break;
                if (flowerIndex == 2) {
                    park("Final shots complete");
                } else {
                    shooter.finishShooting();
                    flower.setUp(true);
                    intake.setPower(0);
                    if (isBlue()) {
                        beginHiveCheck();
                    } else {
                        clearBeforeFlower();
                    }
                }
                break;
            case CHECK_HIVE:
                checkHive(elapsed);
                break;
            case CLEAR_BALL:
                if (elapsed < FlowerPickup.CLEAR_BALL_SECONDS) break;
                intake.setPower(0);
                flower.setUp(false);
                status = "Lowering for flower " + (flowerIndex + 1);
                enter(Phase.LOWER);
                break;
            case LOWER:
                if (elapsed < FlowerPickup.LOWER_SECONDS) break;
                staging = FlowerPickup.staging(isBlue(), flowerIndex);
                approach = FlowerPickup.approach(isBlue(), flowerIndex);
                status = "Approaching flower " + (flowerIndex + 1);
                drive(Phase.APPROACH, shiftedPickup() ? staging : approach);
                break;
            case APPROACH:
                if (arrived(pose)) {
                    if (shiftedPickup()) {
                        status = "Sliding into flower 2 pickup lane";
                        drive(Phase.SHIFT, approach);
                    } else {
                        startPickup(pose, now);
                    }
                } else if (elapsed >= (isBlue() && flowerIndex == 1
                        ? BLUE_SECOND_APPROACH_TIMEOUT : APPROACH_TIMEOUT)) {
                    park("Flower " + (flowerIndex + 1) + " approach timeout");
                }
                break;
            case SHIFT:
                if (arrived(pose)) {
                    startPickup(pose, now);
                } else if (elapsed >= SHIFT_TIMEOUT) {
                    park("Flower 2 slide timeout");
                }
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
                    drive(Phase.BACK_OUT, staging);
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
                    drive(Phase.BACK_OUT, staging);
                }
                break;
            case BACK_OUT:
                if (arrived(pose)) {
                    if (now >= HiveGardenTuning.PARK_START_SECONDS) {
                        park(parkingReason.isEmpty() ? "Time cutoff after backing out" : parkingReason);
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
        RobotLog.ii(TAG, "%.2fs %s | %s | pose %s | goal %s", phaseStart, phase, status, follower.pose(), goal);
    }

    private void startPickup(Pose pose, double now) {
        intake.setPower(1);
        status = "Collecting flower " + (flowerIndex + 1);
        pickup = new FlowerPickup(approach, pose, now);
        follower.manual(Math.max(0, Math.min(0.25, FlowerPickup.CREEP_POWER)), 0, 0);
        enter(Phase.CREEP);
    }

    private void clearBeforeFlower() {
        intake.setPower(-1);
        status = "Clearing before flower " + (flowerIndex + 1);
        enter(Phase.CLEAR_BALL);
    }

    private void beginHiveCheck() {
        if (limelight == null) {
            RobotLog.ii(TAG, "Limelight missing. Keeping the current shooting side.");
            clearBeforeFlower();
            return;
        }
        checkingOppositeSide = blueHiveTipped;
        hiveFrames = blueTagFrames = 0;
        lastTagIds.clear();
        LLResult latest = limelight.getLatestResult();
        lastTagFrame = latest == null ? Double.NaN : latest.getTimestamp();
        status = "Checking for Blue hive tags from the shooting pose";
        enter(Phase.CHECK_HIVE);
    }

    private void checkHive(double elapsed) {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.getPipelineIndex() == HiveGardenAuto.HIVE_PIPELINE_INDEX
                && result.getStaleness() <= MAX_TAG_FRAME_AGE_MS && Double.isFinite(result.getTimestamp())
                && result.getTimestamp() != lastTagFrame) {
            lastTagFrame = result.getTimestamp();
            hiveFrames++;
            lastTagIds.clear();
            boolean found = false;
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    lastTagIds.add(tag.getFiducialId());
                    found |= HiveGardenAuto.isHiveTag(tag.getFiducialId(), true);
                }
            }
            if (found) blueTagFrames++;
        }
        if (elapsed < HiveGardenTuning.HIVE_CHECK_SECONDS) return;
        HiveGardenAuto.HiveCheck check = hiveViewDecision(hiveFrames, blueTagFrames);
        if (check == HiveGardenAuto.HiveCheck.NO_DECISION && elapsed < HIVE_READ_TIMEOUT) return;
        blueHiveTipped = oppositeShotAfterCheck(checkingOppositeSide, check);
        RobotLog.ii(TAG, "Hive check %s (%d/%d Blue tag frames) | Next shot %s",
                check, blueTagFrames, hiveFrames, shotCell());
        clearBeforeFlower();
    }

    private boolean shootOppositeCell() {
        return isBlue() ? blueHiveTipped : flowerIndex == 2;
    }

    private String shotCell() {
        return shootOppositeCell() ? "Opposite cell" : "Starting cell";
    }

    private void aim() {
        status = shotCell();
        shooter.spinUp();
        drive(Phase.AIM, shotPose(isBlue(), shootOppositeCell() ? 2 : 0));
    }

    private void drive(Phase next, Pose target) {
        boolean fromWall = phase == Phase.INIT;
        boolean leavingShift = phase == Phase.SHIFT && next == Phase.PARK;
        Pose current = fromWall ? start : follower.pose();
        Pose routeStart = fromWall ? wallExit(isBlue()) : current;
        boolean leavingOppositeShot = isBlue() && goal != null && goal.y() == shotPose(true, 2).y()
                && current.y() < blueFinalTurn().y();
        goal = target;
        enter(next);
        if (Math.hypot(current.x() - target.x(), current.y() - target.y()) < 0.5) {
            follower.hold(target);
            return;
        }
        if (leavingOppositeShot) {
            routeStart = blueFinalTurn();
            if (!map.segmentAllowed(current, routeStart)) {
                finish("No route away from opposite shot");
                return;
            }
        }
        if (leavingShift) routeStart = staging;
        List<Pose> points = route(next, routeStart, target);
        if (points == null) {
            finish("No route to " + next);
            return;
        }
        if (fromWall || leavingOppositeShot || leavingShift) points.add(0, current);
        follower.follow(HiveGardenAuto.pathThrough(points));
    }

    private List<Pose> route(Phase next, Pose current, Pose target) {
        if (next == Phase.SHIFT) {
            // Turn at staging, then slide with the same heading into the narrow pickup lane.
            return Arrays.asList(current, target);
        }
        if (next == Phase.BACK_OUT && shiftedPickup()) {
            // Back straight away from the flower, then undo the shift before turning.
            List<Pose> points = new ArrayList<>();
            points.add(current);
            if (Math.hypot(current.x() - approach.x(), current.y() - approach.y()) > 0.5) {
                points.add(approach);
            }
            points.add(target);
            return points;
        }
        if (next == Phase.AIM && isBlue() && flowerIndex == 2 && shootOppositeCell()) {
            Pose turn = blueFinalTurn();
            if (!map.segmentAllowed(turn, target)) return null;
            List<Pose> points = map.route(current, turn);
            if (points != null) points.add(target);
            return points;
        }
        return map.route(current, target);
    }

    private boolean arrived(Pose pose) {
        return !follower.isBusy() && Math.hypot(pose.x() - goal.x(), pose.y() - goal.y()) <= 1.5
                && Math.abs(HiveGardenAuto.normalize(pose.heading() - goal.heading())) <= Math.toRadians(4);
    }

    private void park(String reason) {
        parkingReason = reason;
        status = reason;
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
        enter(Phase.DONE);
        stop();
    }

    @Override protected final void stopAuto() {
        if (follower != null) stopDrive();
        Constants.drivetrainConfig.manualBrakeMode.set(previousBrakeMode);
        if (intake != null) intake.setPower(0);
        if (shooter != null) {
            shooter.finishShooting();
            shooter.stop();
        }
        if (limelight != null) limelight.stop();
        if (flower != null && phase != Phase.INIT) flower.setUp(true);
        if (poseMemory != null) poseMemory.finishAuto();
    }

    private void showTelemetry() {
        telemetry.addData("Phase", phase);
        telemetry.addData("Status", status);
        if (!parkingReason.isEmpty()) telemetry.addData("Parking reason", parkingReason);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        if (phase == Phase.INIT) {
            telemetry.addData("Start X / Y / deg", "%.1f / %.1f / %.1f",
                    start.x(), start.y(), (Math.toDegrees(start.heading()) + 360) % 360);
            telemetry.addData("Shot target (ticks/s)", "%.0f", shooter.baseTarget());
            telemetry.addData("Clear / lower (s)", "%.2f / %.2f",
                    FlowerPickup.CLEAR_BALL_SECONDS, FlowerPickup.LOWER_SECONDS);
            telemetry.addData("Flower 2 approach X (in)", "%.1f", FlowerPickup.approach(isBlue(), 1).x());
        }
        telemetry.addData("Pose", follower.pose());
        if (goal != null) telemetry.addData("Goal", goal);
        telemetry.addData("Seconds", "%.2f", clock.seconds());
        if (isBlue()) {
            telemetry.addData("Last hive check from", checkingOppositeSide ? "Opposite cell" : "Starting cell");
            telemetry.addData("Blue tag frames / total", "%d / %d", blueTagFrames, hiveFrames);
            telemetry.addData("Last tag IDs", lastTagIds);
            telemetry.addData("Selected hive shot", shotCell());
        }
        if (phase == Phase.CREEP) {
            telemetry.addData("Forward (in)", "%.2f", pickup.progress(follower.pose()));
        }
        shooter.addTelemetry(telemetry);
        telemetry.update();
    }
}
