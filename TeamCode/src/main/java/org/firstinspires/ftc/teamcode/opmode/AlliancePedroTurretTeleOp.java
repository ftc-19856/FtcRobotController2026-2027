package org.firstinspires.ftc.teamcode.opmode;

import android.util.Log;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmode.FieldPoseMemory.Source;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Toggle;

abstract class AlliancePedroTurretTeleOp extends PedroHiveTurretAim {
    private static final double FULL_SPEED_TICKS_PER_SECOND = TuningFlywheelControl.FULL_SPEED_TICKS_PER_SECOND;
    private static final double POSE_LOG_SECONDS = 0.25;

    private final String alliance;
    private final Pose autoStart;
    private final double targetX;
    private final HiveSideSelector hiveSide;

    private final Gamepad previousSpeedButtons = new Gamepad();
    private final PanelsDriver panelsDriver = new PanelsDriver();
    private DcMotor intake;
    private IntakeLoad intakeLoad;
    private TransferStage2 transferStage2;
    private TransferColor transferColor;
    private DcMotorEx flywheel;
    private Servo blocker;
    private TeleOpBlocker feed;
    private boolean blockerOpen;
    private Servo flowerServo;
    private FlowerIntake flowerIntake;
    private Toggle intakeToggle;
    private Toggle flowerIntakeToggle;
    private Toggle shootingToggle;
    private TuningFlywheelControl flywheelControl;
    private double previousSpeedUpdate;
    private double speedTrim;
    private double lastPoseLog = Double.NEGATIVE_INFINITY;
    private FieldPoseMemory poseMemory;
    private Pose savedPose;
    private Pose lastAutoStart;
    private boolean previousLost;
    private boolean lostMarked;
    private double startTime;
    private Source poseSource;
    private TeleOpDriveMode driveMode;
    private double imuOffset;
    private boolean started;

    AlliancePedroTurretTeleOp(String alliance, Pose autoStart, double targetX,
                              double startingUpY, double startingDownY) {
        this.alliance = alliance;
        this.autoStart = autoStart;
        this.targetX = targetX;
        this.hiveSide = new HiveSideSelector(startingUpY, startingDownY);
    }

    @Override
    public void init() {
        // Release any hold left by autonomous. Only START may command a position.
        flowerServo = hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO);
        if (flowerServo instanceof ServoImplEx) ((ServoImplEx) flowerServo).setPwmDisable();
        super.init();
        hiveSide.reset();
        driveMode = new TeleOpDriveMode(gamepad1);
        poseMemory = new FieldPoseMemory(hardwareMap, autoStart.x() > 72);
        savedPose = poseMemory.saved();
        lastAutoStart = poseMemory.autoStart(autoStart);
        previousLost = poseMemory.lost();
        lostMarked = false;
        poseSource = Source.AUTOMATIC;
        started = false;
        intake = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR);
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeLoad = new IntakeLoad(intake);
        transferStage2 = new TransferStage2(hardwareMap);
        transferColor = new TransferColor(hardwareMap);
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_MOTOR);
        flywheel.setPower(0);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        blocker = hardwareMap.get(Servo.class, RobotConfig.BLOCKER_SERVO);
    }

    @Override
    public void init_loop() {
        panelsDriver.addTo(gamepad1);
        super.init_loop();
    }

    @Override
    protected PinpointConfig pinpointConfig() { return Constants.retainPinpointPoseConfig(); }

    @Override
    protected void showStartPose(Pose pose) {
        if (gamepad1.dpad_up) poseSource = Source.AUTO_START;
        if (gamepad1.dpad_down) poseSource = Source.LIVE_PINPOINT;
        if (gamepad1.dpad_left && savedPose != null) poseSource = Source.SAVED;
        if (gamepad1.dpad_right) poseSource = Source.AUTOMATIC;
        Source source = poseSource.resolve(pose, savedPose, previousLost);
        if (source == Source.AUTO_START) {
            telemetry.addLine("RESETTING TO THE AUTO START MARK: the robot must be parked on it.");
        } else if (previousLost && source == Source.SAVED) {
            telemetry.addLine("POSITION WAS LOST: using the last good one. If the robot moved since, "
                    + "park on the auto start mark and press D-pad up.");
        }
        telemetry.addData("Pose source", (poseSource == Source.AUTOMATIC ? "Automatic: " : "") + source);
        showPose("Live Pinpoint", pose);
        showPose("Saved " + alliance, savedPose);
        showPose("Selected start", selectedPose(source, pose));
        if (flowerServo != null) {
            telemetry.addData("Flower target at START", FlowerIntake.store.flowerUp() ? "Up" : "Down");
        }
        driveMode.selectDuringInit(gamepad1, telemetry);
        if (driveMode.fieldCentric()) telemetry.addLine("Stick up moves away from the alliance wall.");
        telemetry.addLine("INIT D-pad: right where it was last (automatic) | left saved | down live | up reset to "
                + alliance + " auto start mark");
    }

    private void showPose(String label, Pose pose) {
        if (FieldPoseMemory.valid(pose)) {
            telemetry.addData(label, "%.1f, %.1f in / %.1f deg", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()));
        } else {
            telemetry.addData(label, "Unavailable");
        }
    }

    private Pose selectedPose(Source source, Pose live) {
        if (source == Source.SAVED) return savedPose;
        if (source == Source.AUTO_START) return lastAutoStart;
        return live;
    }

    @Override
    protected Pose initializeFieldPose(PinpointLocalizer localizer) {
        Pose live = localizer.pose();
        poseSource = poseSource.resolve(live, savedPose, previousLost);
        // A late Pinpoint must not be told the robot is still where it was at START.
        if (poseSource != Source.LIVE_PINPOINT
                && getRuntime() - startTime > FieldPoseCheck.HOLD_SECONDS) return null;
        Pose selected = selectedPose(poseSource, live);
        if (!FieldPoseMemory.valid(selected)) return null;
        if (poseSource != Source.LIVE_PINPOINT) localizer.setPose(selected);
        poseMemory.clearLost();
        Log.i("TeleOpPose", String.format(java.util.Locale.US, "%s START source %s at %.1f/%.1f/%.1fdeg",
                alliance, poseSource, selected.x(), selected.y(), Math.toDegrees(selected.heading())));
        return selected;
    }

    @Override
    public void start() {
        panelsDriver.addTo(gamepad1);
        flowerIntake = FlowerIntake.startTeleOp(flowerServo);
        logFlowerCommand();
        startTime = getRuntime();
        super.start();
        drive.resetYaw();
        imuOffset = 0;
        intakeToggle = new Toggle(false, gamepad1.x);
        flowerIntakeToggle = new Toggle(flowerIntake.targetUp(), gamepad1.b);
        shootingToggle = new Toggle(false, gamepad1.y);
        flywheelControl = TuningFlywheelControl.forTeleOp(FULL_SPEED_TICKS_PER_SECOND);
        previousSpeedUpdate = getRuntime();
        speedTrim = 0;
        previousSpeedButtons.copy(gamepad1);
        feed = new TeleOpBlocker();
        setBlocker(false);
        started = true;
    }

    @Override
    public void loop() {
        panelsDriver.addTo(gamepad1);
        shootingToggle.update(gamepad1.y);
        super.loop();
    }

    @Override
    protected boolean turretHomingEnabled() { return true; }

    @Override
    protected void pauseForTurretHoming() {
        setBlocker(false);
        flywheel.setPower(0);
        intake.setPower(0);
        transferStage2.stop();
    }

    @Override
    protected void driveRobot(Pose pose) {
        if (!driveMode.fieldCentric()) {
            telemetry.addData("Drive", driveMode.name());
            super.driveRobot(pose);
            return;
        }
        double imuYaw = drive.getYawRadians();
        double yaw;
        if (hasFieldPose() && FieldPoseMemory.valid(pose)) {
            // Driver forward is -X from the Blue wall and +X from the Red wall.
            yaw = pose.heading() - (autoStart.x() > 72 ? Math.PI : 0);
            // Keep the same stick frame if Pinpoint temporarily loses its reading.
            if (Double.isFinite(imuYaw)) imuOffset = yaw - imuYaw;
            telemetry.addData("Drive", "Field-centric, " + alliance + " wall");
        } else if (Double.isFinite(imuYaw)) {
            yaw = imuYaw + imuOffset;
            telemetry.addData("Drive", "Field-centric, Hub IMU fallback");
        } else {
            yaw = 0;
            telemetry.addData("Drive", "Robot-centric, no heading");
        }
        drive.driveFieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, yaw);
    }

    private void logFlowerCommand() {
        if (flowerServo != null) {
            Log.i("TeleOpFlower", alliance + " command " + flowerIntake.commandedPosition());
        }
    }

    @Override
    protected final double hiveX() { return targetX; }

    @Override
    protected final double hiveY() { return hiveSide.targetY(); }

    @Override
    protected final void updateHiveTarget(Pose pose) { hiveSide.update(pose.y()); }

    @Override
    protected void afterAimUpdate(Pose pose, double targetAngle, double actualAngle) {
        // Save only fresh, accepted readings, never a stand-in during a dropout.
        if (fieldPoseTrusted()) poseMemory.record(pose);
        // Driving without a position makes the saved pose stale, even if Pinpoint may come back.
        if (hasFieldPose() == lostMarked) {
            lostMarked = !lostMarked;
            if (lostMarked) poseMemory.markLost();
            else poseMemory.clearLost();
        }
        if (fieldPositionLost()) {
            telemetry.addLine("POSITION LOST: park on the auto start mark, restart TeleOp, D-pad up in INIT.");
        }
        intakeToggle.update(gamepad1.x);
        flowerIntakeToggle.update(gamepad1.b);
        boolean flowerIsUp = flowerIntakeToggle.get();
        double previousCommand = flowerIntake.commandedPosition();
        flowerIntake.setUp(flowerIsUp);
        flowerIntake.update();
        if (flowerServo != null && previousCommand != flowerIntake.commandedPosition()) logFlowerCommand();
        double intakePower = FixedTurretIntakeShooterTeleOp.INTAKE_POWER;
        boolean homing = turretHomingBlocksShooting();
        boolean outtake = !homing && gamepad1.left_bumper;
        boolean intakeOn = !homing && !outtake && intakeToggle.get();
        intake.setPower(outtake ? -intakePower : intakeOn ? intakePower : 0);
        int speedChangePercent = (gamepad1.dpad_up && !previousSpeedButtons.dpad_up ? 5 : 0)
                - (gamepad1.dpad_down && !previousSpeedButtons.dpad_down ? 5 : 0)
                + (gamepad1.dpad_right && !previousSpeedButtons.dpad_right ? 1 : 0)
                - (gamepad1.dpad_left && !previousSpeedButtons.dpad_left ? 1 : 0);
        previousSpeedButtons.copy(gamepad1);
        Pose origin = aimOrigin(pose);
        double distance = hasFieldPose() ? Math.hypot(hiveX() - origin.x(), hiveY() - origin.y()) : Double.NaN;
        double baseSpeed = pollenSpeedTarget(distance);
        // Limit trim to ±20 percentage points so the running shooter keeps a positive target.
        double maxTrim = 0.20 * FULL_SPEED_TICKS_PER_SECOND;
        speedTrim = Math.max(-maxTrim, Math.min(maxTrim,
                speedTrim + FULL_SPEED_TICKS_PER_SECOND * speedChangePercent / 100.0));
        double targetSpeed = shootingToggle.get() && !homing
                ? shooterSpeedTarget(baseSpeed + speedTrim, FULL_SPEED_TICKS_PER_SECOND) : 0;
        double encoderSpeed = flywheel.getVelocity();
        double now = getRuntime();
        double power = flywheelControl.power(targetSpeed, encoderSpeed, now - previousSpeedUpdate);
        flywheel.setPower(-power);
        previousSpeedUpdate = now;

        boolean requested = gamepad1.a;
        boolean aimBlocksFeed = turretTrackingBlocksShooting()
                || TurretTracking.outsideShotTolerance(targetAngle, actualAngle);
        boolean open = feed.shouldOpen(requested && !aimBlocksFeed, targetSpeed, encoderSpeed, now);
        if (open && !blockerOpen) {
            Log.i("TeleOpShooter", String.format(java.util.Locale.US,
                    "%s open, hive %.0f/%.0f, distance %.1f in, target %.0f, actual %.0f ticks/s, power %.3f",
                    alliance, hiveX(), hiveY(), distance, targetSpeed, Math.abs(encoderSpeed), power));
        }
        setBlocker(open);
        if (homing) transferStage2.stop();
        else transferStage2.update(intakeOn, outtake, open, now);
        transferStage2.addTelemetry(telemetry);
        if (intakeLoad.update(intakeOn, now)) gamepad1.rumbleBlips(3);
        intakeLoad.addTelemetry(telemetry);
        transferColor.update(now, intakeOn || outtake || open);
        transferColor.addTelemetry(telemetry);
        if (now - lastPoseLog >= POSE_LOG_SECONDS) {
            lastPoseLog = now;
            Log.i("TeleOpPose", String.format(java.util.Locale.US,
                    "%s source %s | %s | shooter target %.0f actual %.0f | distance %.1f | %s | color %s",
                    alliance, poseSource, poseAndTurretLog(), targetSpeed, Math.abs(encoderSpeed), distance,
                    intakeLoad.log(), transferColor.describe()));
        }
        telemetry.addData("Blocker", open ? "Open" : !requested ? "Closed"
                : aimBlocksFeed ? "Waiting for turret aim, hold A" : "Waiting for wheel speed, hold A");
        telemetry.addData("Start pose source", hasFieldPose() ? poseSource : "Pose unavailable");
        telemetry.addData("Automatic hive X / Y", "%.0f / %.0f", hiveX(), hiveY());
        telemetry.addData("Hive distance (in)", Double.isFinite(distance)
                ? String.format(java.util.Locale.US, "%.1f", distance) : "Unavailable");
        telemetry.addData("Shooter target / actual (ticks/s)", "%.0f / %.0f", targetSpeed, Math.abs(encoderSpeed));
        telemetry.addData("Shooter base / trim (ticks/s)", "%.0f / %+.0f", baseSpeed, speedTrim);
        telemetry.addData("Intake", outtake ? "Reverse" : intakeOn ? "On" : "Off");
        if (flowerServo == null) {
            telemetry.addData("Flower intake", "Servo not found: " + RobotConfig.FLOWER_INTAKE_SERVO);
        } else {
            telemetry.addData("Flower command", "%s / %.2f",
                    flowerIntake.moving() ? "Midpoint" : flowerIsUp ? "Up" : "Down",
                    flowerIntake.commandedPosition());
        }
        if (panelsDriver.active()) telemetry.addLine("PANELS GAMEPAD IN USE");
        telemetry.addLine("X intake | Hold LB reverse | Hold A to feed at speed");
        telemetry.addLine("B toggle flower intake | RB switch pollen / nectar");
        telemetry.addLine("Tap LT to home the turret.");
        telemetry.addLine("Y toggle shooter");
        telemetry.addLine("D-pad up/down: shooter trim +/-5 points. Left/right: +/-1 point.");
    }

    private void setBlocker(boolean open) {
        blockerOpen = open;
        blocker.setPosition(open ? ShooterSize.blockerOpenPosition()
                : ShooterSize.blockerBlockedPosition(nectarSelected()));
        if (blocker instanceof ServoImplEx) ((ServoImplEx) blocker).setPwmEnable();
    }

    // The shared calibration (PollenShotSpeed) for the hive being aimed at.
    private double pollenSpeedTarget(double distance) {
        return PollenShotSpeed.target(hiveX(), hiveY(), distance, nectarSelected());
    }

    @Override
    public void stop() {
        if (intake != null) intake.setPower(0);
        if (transferStage2 != null) transferStage2.stop();
        if (flywheel != null) flywheel.setPower(0);
        if (started) setBlocker(false);
        super.stop();
        if (started) poseMemory.save();
    }
}
