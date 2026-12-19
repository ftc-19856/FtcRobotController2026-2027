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
    private static final float FLOWER_INTAKE_TRIGGER_THRESHOLD = 0.5f;

    private final String alliance;
    private final Pose autoStart;
    private final double targetX;
    private final double startingUpY;
    private final double startingDownY;

    private final Gamepad previousSpeedButtons = new Gamepad();
    private DcMotor intake;
    private DcMotorEx flywheel;
    private Servo blocker;
    private boolean blockerOpen;
    private Servo flowerServo;
    private FlowerIntake flowerIntake;
    private Toggle intakeToggle;
    private Toggle flowerIntakeToggle;
    private Toggle shootingToggle;
    private Toggle secondHive;
    private TuningFlywheelControl flywheelControl;
    private double previousSpeedUpdate;
    private double speedTrim;
    private FieldPoseMemory poseMemory;
    private Pose savedPose;
    private Source poseSource;
    private double imuOffset;
    private boolean started;

    AlliancePedroTurretTeleOp(String alliance, Pose autoStart, double targetX,
                              double startingUpY, double startingDownY) {
        this.alliance = alliance;
        this.autoStart = autoStart;
        this.targetX = targetX;
        this.startingUpY = startingUpY;
        this.startingDownY = startingDownY;
    }

    @Override
    public void init() {
        // Release any hold left by autonomous. Only START may command a position.
        flowerServo = hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO);
        if (flowerServo instanceof ServoImplEx) ((ServoImplEx) flowerServo).setPwmDisable();
        super.init();
        poseMemory = new FieldPoseMemory(hardwareMap, autoStart.x() > 72);
        savedPose = poseMemory.saved();
        poseSource = Source.AUTOMATIC;
        started = false;
        intake = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR);
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_MOTOR);
        flywheel.setPower(0);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        blocker = hardwareMap.get(Servo.class, RobotConfig.BLOCKER_SERVO);
    }

    @Override
    protected PinpointConfig pinpointConfig() { return Constants.retainPinpointPoseConfig(); }

    @Override
    protected void showStartPose(Pose pose) {
        if (gamepad1.dpad_up) poseSource = Source.AUTO_START;
        if (gamepad1.dpad_down) poseSource = Source.LIVE_PINPOINT;
        if (gamepad1.dpad_left && savedPose != null) poseSource = Source.SAVED;
        if (gamepad1.dpad_right) poseSource = Source.AUTOMATIC;
        Source source = poseSource.resolve(pose, savedPose);
        telemetry.addData("Pose source", (poseSource == Source.AUTOMATIC ? "Automatic: " : "") + source);
        showPose("Live Pinpoint", pose);
        showPose("Saved " + alliance, savedPose);
        showPose("Selected start", selectedPose(source, pose));
        telemetry.addLine("Field-centric drive. Stick up moves away from the alliance wall.");
        telemetry.addLine("INIT D-pad: right automatic | left saved | down live | up " + alliance + " auto start");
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
        if (source == Source.AUTO_START) return autoStart;
        return live;
    }

    @Override
    protected boolean initializeFieldPose(PinpointLocalizer localizer) {
        Pose live = localizer.pose();
        poseSource = poseSource.resolve(live, savedPose);
        Pose selected = selectedPose(poseSource, live);
        if (!FieldPoseMemory.valid(selected)) return false;
        if (poseSource != Source.LIVE_PINPOINT) localizer.setPose(selected);
        return true;
    }

    @Override
    public void start() {
        super.start();
        drive.resetYaw();
        imuOffset = 0;
        intakeToggle = new Toggle(false, gamepad1.x);
        flowerIntakeToggle = new Toggle(true, flowerIntakeTriggerPressed());
        flowerIntake = new FlowerIntake(flowerServo);
        shootingToggle = new Toggle(false, gamepad1.y);
        secondHive = new Toggle(false, gamepad1.b);
        flywheelControl = TuningFlywheelControl.forTeleOp(FULL_SPEED_TICKS_PER_SECOND);
        previousSpeedUpdate = getRuntime();
        speedTrim = 0;
        previousSpeedButtons.copy(gamepad1);
        setBlocker(false);
        started = true;
    }

    @Override
    public void loop() {
        secondHive.update(gamepad1.b);
        shootingToggle.update(gamepad1.y);
        super.loop();
    }

    @Override
    protected boolean turretAimEnabled() { return shootingToggle != null && shootingToggle.get(); }

    @Override
    protected void driveRobot(Pose pose) {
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

    private boolean flowerIntakeTriggerPressed() {
        return gamepad1.right_trigger > FLOWER_INTAKE_TRIGGER_THRESHOLD;
    }

    @Override
    protected final double hiveX() { return targetX; }

    @Override
    protected final double hiveY() {
        return secondHive != null && secondHive.get() ? startingDownY : startingUpY;
    }

    @Override
    protected void afterAimUpdate(Pose pose, double targetAngle, double actualAngle) {
        if (hasFieldPose()) poseMemory.record(pose);
        intakeToggle.update(gamepad1.x);
        flowerIntakeToggle.update(flowerIntakeTriggerPressed());
        boolean flowerIsUp = flowerIntakeToggle.get();
        flowerIntake.setUp(flowerIsUp);
        flowerIntake.update();
        double intakePower = FixedTurretIntakeShooterTeleOp.INTAKE_POWER;
        if (gamepad1.left_bumper) {
            intake.setPower(-intakePower);
        } else {
            intake.setPower(intakeToggle.get() ? intakePower : 0);
        }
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
        double targetSpeed = shootingToggle.get()
                ? shooterSpeedTarget(baseSpeed + speedTrim, FULL_SPEED_TICKS_PER_SECOND) : 0;
        double encoderSpeed = flywheel.getVelocity();
        double now = getRuntime();
        double power = flywheelControl.power(targetSpeed, encoderSpeed, now - previousSpeedUpdate);
        flywheel.setPower(-power);
        previousSpeedUpdate = now;

        boolean requested = gamepad1.a;
        boolean open = shouldOpenBlocker(requested, blockerOpen, targetSpeed, encoderSpeed);
        if (open && !blockerOpen) {
            Log.i("TeleOpShooter", String.format(java.util.Locale.US,
                    "%s open, hive %.0f/%.0f, distance %.1f in, target %.0f, actual %.0f ticks/s, power %.3f",
                    alliance, hiveX(), hiveY(), distance, targetSpeed, Math.abs(encoderSpeed), power));
        }
        setBlocker(open);
        telemetry.addData("Blocker", open ? "Open" : requested ? "Waiting for wheel speed, hold A" : "Closed");
        telemetry.addData("Start pose source", hasFieldPose() ? poseSource : "Pose unavailable");
        telemetry.addData("Hive X / Y", "%.0f / %.0f", hiveX(), hiveY());
        telemetry.addData("Hive distance (in)", Double.isFinite(distance)
                ? String.format(java.util.Locale.US, "%.1f", distance) : "Unavailable");
        telemetry.addData("Shooter target / actual (ticks/s)", "%.0f / %.0f", targetSpeed, Math.abs(encoderSpeed));
        telemetry.addData("Shooter base / trim (ticks/s)", "%.0f / %+.0f", baseSpeed, speedTrim);
        telemetry.addData("Intake", gamepad1.left_bumper ? "Reverse" : (intakeToggle.get() ? "On" : "Off"));
        telemetry.addData("Flower intake", flowerServo == null
                ? "Servo not found: " + RobotConfig.FLOWER_INTAKE_SERVO
                : (flowerIsUp ? "Up" : "Down"));
        telemetry.addLine("X intake | Hold LB reverse | Hold A blocker open");
        telemetry.addLine("RT toggle flower intake | RB switch pollen / nectar");
        telemetry.addLine("Y toggle shooter and turret aim | B switch hive");
        telemetry.addLine("D-pad up/down: shooter trim +/-5 points. Left/right: +/-1 point.");
    }

    static boolean shouldOpenBlocker(boolean requested, boolean alreadyOpen, double target, double actual) {
        // Releasing A cancels a pending feed. Once open, don't cycle the servo mid-batch.
        if (!requested) return false;
        if (alreadyOpen || target == 0) return true;
        return Double.isFinite(target) && Double.isFinite(actual)
                && !TuningFlywheelControl.tooFast(target, actual);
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
        if (flywheel != null) flywheel.setPower(0);
        if (started) setBlocker(false);
        super.stop();
        if (started) poseMemory.save();
    }
}
