package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Toggle;

@Configurable
@TeleOp(name = "Pedro Hive Turret Aim", group = "Test")
public class PedroHiveTurretAim extends OpMode {
    private static final Pose BLUE_START = new BlueAlliancePaths().start;
    protected static final double HIVE_X = 83;
    protected static final double HIVE_Y = 83;
    private static final double CALIBRATION_ANGLE_DEGREES = -45;
    private static final double TURRET_POWER = 0.15;
    private static final double MAX_TURRET_DEGREES = 90;
    private static final String HIVE_OUT_OF_RANGE = "Hive outside turret range. Turn robot to aim.";

    // Encoder change per degree of counterclockwise turret rotation, including gearing.
    // Measured in INIT: 238 straight ahead, -139 at 90 degrees clockwise.
    public static double TURRET_TICKS_PER_DEGREE = (-139 - 238) / -90.0;

    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    protected MecanumDrive drive;
    private DcMotor turret;
    private int forwardTicks;
    private double ticksPerDegree;
    private double targetDegrees;
    private boolean atTravelLimit;
    private boolean poseInitialized;
    private boolean waitingForPinpoint;
    private String poseStartStatus;
    private Integer calibrationForwardTicks;
    private boolean previousX;
    private boolean previousY;
    private ShooterSize shooterSize;
    private Toggle nectarMode;
    private final FieldPoseCheck poseCheck = new FieldPoseCheck();
    private final ParkedHeading parkedHeading = new ParkedHeading();
    private final TurretSettle turretSettle = new TurretSettle();
    private int turretTarget;
    private boolean turretResting;
    // The field position aim, shot speed and drive may use this loop; null when there is none.
    private Pose fieldPose;
    private boolean started;
    private boolean holding;
    private boolean centering;
    private String turretState = "Unpowered";

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        drive = new MecanumDrive(hardwareMap);
        turret = hardwareMap.get(DcMotor.class, RobotConfig.TURRET_MOTOR);
        turret.setPower(0);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PinpointConfig config = pinpointConfig();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        localizer = new PinpointLocalizer(hardwareMap, config);
        poseInitialized = false;
        waitingForPinpoint = false;
        poseStartStatus = "Waiting for Pinpoint";
        calibrationForwardTicks = null;
        previousX = false;
        previousY = false;
        shooterSize = new ShooterSize(hardwareMap);
        poseCheck.clear();
        fieldPose = null;
        started = false;
        holding = false;
        centering = false;
        turretState = "Unpowered";
    }

    @Override
    public void init_loop() {
        localizer.update();
        int encoderTicks = turret.getCurrentPosition();
        if (gamepad1.x && !previousX) {
            calibrationForwardTicks = encoderTicks;
            TurretZero.set(encoderTicks);
        }
        if (gamepad1.y && !previousY && calibrationForwardTicks != null) {
            TURRET_TICKS_PER_DEGREE = (encoderTicks - (double) calibrationForwardTicks)
                    / CALIBRATION_ANGLE_DEGREES;
        }
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        showStartPose(localizer.pose());
        if (TurretZero.known(encoderTicks, TURRET_TICKS_PER_DEGREE)) {
            telemetry.addData("Turret angle now (deg CCW)", "%.0f, straight ahead remembered",
                    (encoderTicks - TurretZero.atStart(encoderTicks, TURRET_TICKS_PER_DEGREE)) / TURRET_TICKS_PER_DEGREE);
            telemetry.addLine("If that angle is wrong: point the turret straight ahead and press X.");
        } else {
            telemetry.addLine("Point the turret straight ahead before START.");
        }
        telemetry.addLine("Left stick moves the robot. Right stick turns it after START.");
        telemetry.addLine("Optional recalibration: X straight ahead, Y at 45 degrees clockwise.");
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Turret encoder ticks", encoderTicks);
        if (calibrationForwardTicks != null) {
            telemetry.addData("Calibration forward ticks", calibrationForwardTicks);
        }
        telemetry.addData("Calibrated ticks/degree", "%.4f", TURRET_TICKS_PER_DEGREE);
        telemetry.update();
    }

    @Override
    public void start() {
        nectarMode = new Toggle(false, shooterSizeButton());
        shooterSize.set(false);
        // Settle turret zero at START, even if Pinpoint is still starting up.
        ticksPerDegree = TURRET_TICKS_PER_DEGREE;
        forwardTicks = TurretZero.atStart(turret.getCurrentPosition(), ticksPerDegree);
        // Hold the turret in place from START on, whether or not aim or Pinpoint is ready.
        // Left alone it drifted up to 4.5 degrees on 12-19, so moveTurret() brings it back.
        started = true;
        waitingForPinpoint = true;
        turretSettle.reset();
        turretResting = true; // INIT's motor mode can't run to a position; moveTurret sets the mode.
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        holdTurret();
        localizer.update();
        tryInitializePose();
    }

    private boolean pinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void tryInitializePose() {
        if (!pinpointReady()) return;
        waitingForPinpoint = false;
        Pose established = initializeFieldPose(localizer);
        if (established == null) {
            poseStartStatus = "Field pose unavailable. Select a known start pose in INIT.";
            return;
        }
        targetDegrees = 0;
        atTravelLimit = false;
        poseInitialized = true;
        // Anchor to the pose just set: localizer.pose() may still hold the reading from before.
        poseCheck.reset(established, getRuntime());
    }

    /**
     * Keep the turret where it is: on entering hold, capture the encoder position and return to
     * it if the turret is moved. Once the field position is lost, center the turret instead, so
     * the driver can aim by pointing the robot until TeleOp is restarted.
     * Only START may power the turret; INIT leaves it unpowered.
     */
    private void holdTurret() {
        if (!started) return;
        boolean center = fieldPositionLost();
        if (!holding || center != centering) {
            turretTarget = center ? forwardTicks : turret.getCurrentPosition();
            centering = center;
            holding = true;
        }
        moveTurret(turretTarget);
    }

    /** Run the turret to a position, then rest it on the brake until it is off target again. */
    private void moveTurret(int target) {
        turretTarget = target;
        int actual = turret.getCurrentPosition();
        boolean rest = turretSettle.rest(target, actual, getRuntime());
        if (rest) {
            turret.setPower(0);
            if (!turretResting) turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            turret.setTargetPosition(target);
            if (turretResting) turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(TURRET_POWER * TurretSettle.powerFraction(target, actual));
        }
        turretResting = rest;
    }

    /** No usable field position for the rest of this run; only a restart can set one. */
    protected final boolean fieldPositionLost() {
        return poseInitialized ? poseCheck.state() == FieldPoseCheck.State.LOST
                : started && !waitingForPinpoint;
    }

    /** Hold or aim state of the turret, for telemetry and logs. */
    protected final String turretState() { return turretState; }

    /** Whether this loop's field position is a fresh, accepted Pinpoint reading. */
    protected final boolean fieldPoseTrusted() { return poseInitialized && poseCheck.mayRecord(); }

    /** Pinpoint, field position and turret state in one line, for logcat. */
    protected final String poseAndTurretLog() {
        Pose reading = localizer.pose();
        return String.format(java.util.Locale.US,
                "pinpoint %s %.1f/%.1f/%.1fdeg pods %d/%d creep %.1f | field %s | turret %s target %d actual %d zero %d",
                pinpoint.getDeviceStatus(), reading.x(), reading.y(), Math.toDegrees(reading.heading()),
                pinpoint.getEncoderX(), pinpoint.getEncoderY(), parkedHeading.cancelledDegrees(),
                fieldPoseStatus(), turretState, turretTarget, turret.getCurrentPosition(),
                forwardTicks);
    }

    /** The field position check's state and the reason for it. */
    protected final String fieldPoseStatus() {
        return poseInitialized ? poseCheck.state() + ": " + poseCheck.reason() : poseStartStatus;
    }

    @Override
    public void loop() {
        nectarMode.update(shooterSizeButton());
        shooterSize.set(nectarSelected());
        telemetry.addData("Shooter size", shooterSize.connected()
                ? (nectarSelected() ? "Nectar" : "Pollen")
                : "Servo not found: " + RobotConfig.SHOOTER_SIZE_SERVO);
        localizer.update();
        if (waitingForPinpoint) tryInitializePose();
        Pose reading = localizer.pose();
        double now = getRuntime();
        if (poseInitialized) poseCheck.update(pinpointReady(), reading, now);
        if (fieldPoseTrusted()) {
            Pose parked = parkedHeading.update(pinpoint.getEncoderX(), pinpoint.getEncoderY(), reading, now);
            if (parked != null) {
                localizer.setPose(parked);
                reading = parked;
            }
        } else {
            parkedHeading.clear();
        }
        fieldPose = poseInitialized ? poseCheck.usable(reading, now) : null;
        // Without a field position, subclasses still get the raw reading but hasFieldPose() is false.
        Pose pose = fieldPose != null ? fieldPose : reading;
        String status;
        if (!turretAimEnabled()) {
            atTravelLimit = false;
            status = "Turret aim off";
        } else if (!poseInitialized) {
            status = poseStartStatus;
        } else if (poseCheck.state() == FieldPoseCheck.State.LOST) {
            status = "Field position lost (" + poseCheck.reason() + ")";
        } else if (poseCheck.state() != FieldPoseCheck.State.TRUSTED) {
            status = "Waiting for a trusted Pinpoint reading";
        } else if (!Double.isFinite(ticksPerDegree) || ticksPerDegree == 0) {
            status = "Calibrate turret in INIT before starting";
        } else {
            status = aim(pose);
        }
        boolean aiming = status.equals("Tracking") || status.equals(HIVE_OUT_OF_RANGE);
        if (!aiming) holdTurret();
        turretState = (aiming ? "Aim" : centering ? "Center" : "Hold") + (turretResting ? " resting" : " moving");
        driveRobot(pose);
        telemetry.addData("Aim", status);
        telemetry.addData("Field position", fieldPoseStatus());
        telemetry.addData("Pinpoint X / Y / heading (deg)", "%.1f / %.1f / %.1f",
                reading.x(), reading.y(), Math.toDegrees(reading.heading()));
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Pod ticks X / Y", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
        telemetry.addData("Heading creep cancelled (deg)", "%.1f", parkedHeading.cancelledDegrees());
        telemetry.addData("Turret " + turretState + " target / actual ticks", "%d / %d",
                turretTarget, turret.getCurrentPosition());
        telemetry.addData("Turret zero ticks", forwardTicks);
        telemetry.addData("Turret ticks per CCW degree", "%.4f", ticksPerDegree);
        int encoderTicks = turret.getCurrentPosition();
        telemetry.addData("Turret encoder ticks", encoderTicks);
        telemetry.addData("Turret limits (deg from center)", "CW %.0f / CCW %.0f",
                MAX_TURRET_DEGREES, MAX_TURRET_DEGREES);
        if (poseInitialized && Double.isFinite(ticksPerDegree) && ticksPerDegree != 0) {
            double angle = (encoderTicks - (double) forwardTicks) / ticksPerDegree;
            double limit = Math.floor(MAX_TURRET_DEGREES * Math.abs(ticksPerDegree)) / Math.abs(ticksPerDegree);
            telemetry.addData("Turret travel left (deg)", "CW %.1f / CCW %.1f",
                    Math.max(0, limit + angle), Math.max(0, limit - angle));
        }
        if (status.equals("Tracking")) {
            afterAimUpdate(pose, targetDegrees, (encoderTicks - (double) forwardTicks) / ticksPerDegree);
        } else {
            afterAimUpdate(pose, Double.NaN, Double.NaN);
        }
        telemetry.update();
    }

    protected void driveRobot(Pose pose) {
        drive.driveRobotCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
    }

    protected void afterAimUpdate(Pose pose, double targetAngle, double actualAngle) { }

    protected boolean turretAimEnabled() { return true; }

    /** Button that switches the shooter between pollen and nectar size. */
    protected boolean shooterSizeButton() { return gamepad1.right_bumper; }

    /** Apply the selected projectile's speed after the pollen setting and driver trim. */
    protected final double shooterSpeedTarget(double pollenTarget, double fullSpeed) {
        return TuningFlywheelControl.targetForMode(pollenTarget,
                nectarMode != null && nectarMode.get(), fullSpeed);
    }

    protected PinpointConfig pinpointConfig() { return Constants.localizerConfig; }

    /** Establish the field pose at START and return it, or null if none is known. */
    protected Pose initializeFieldPose(PinpointLocalizer localizer) {
        localizer.setPose(BLUE_START);
        return BLUE_START;
    }

    protected void showStartPose(Pose pose) {
        telemetry.addData("Blue start X / Y / heading (deg)", "%.1f / %.1f / %.1f",
                BLUE_START.x(), BLUE_START.y(), Math.toDegrees(BLUE_START.heading()));
    }

    protected Pose aimOrigin(Pose pose) { return pose; }

    /** Whether aim, shot speed and field-centric drive may use this loop's pose. */
    protected boolean hasFieldPose() {
        return poseInitialized && fieldPose != null;
    }

    protected double hiveX() { return HIVE_X; }

    protected double hiveY() { return HIVE_Y; }

    private String aim(Pose pose) {
        Pose origin = aimOrigin(pose);
        double targetX = hiveX();
        double targetY = hiveY();
        if (!Double.isFinite(targetX) || !Double.isFinite(targetY)) return "Hive position unavailable";
        double dx = targetX - origin.x();
        double dy = targetY - origin.y();
        double requestedDegrees = Math.toDegrees(Math.atan2(dy, dx) - pose.heading());
        double distance = Math.hypot(dx, dy);
        if (!Double.isFinite(requestedDegrees) || !Double.isFinite(distance)) {
            return "Invalid robot pose";
        }
        if (distance < 1) return "Too close to hive to define aim";

        int currentTicks = turret.getCurrentPosition();
        double currentDegrees = (currentTicks - (double) forwardTicks) / ticksPerDegree;
        double bearing = Math.IEEEremainder(requestedDegrees, 360);
        boolean outsideRange = Math.abs(bearing) > MAX_TURRET_DEGREES;
        // Stay on the same stop if an out-of-range bearing crosses the rear of the robot.
        double nextTargetDegrees = outsideRange
                ? Math.copySign(MAX_TURRET_DEGREES, atTravelLimit ? targetDegrees : bearing) : bearing;
        double requestedTicks = forwardTicks + limitedTickOffset(nextTargetDegrees, ticksPerDegree);
        if (!Double.isFinite(requestedTicks) || requestedTicks < Integer.MIN_VALUE
                || requestedTicks > Integer.MAX_VALUE) {
            return "Invalid turret target";
        }
        targetDegrees = nextTargetDegrees;
        atTravelLimit = outsideRange;
        int targetTicks = (int) Math.round(requestedTicks);
        holding = false;
        moveTurret(targetTicks);
        telemetry.addData("Turret target / actual (deg)", "%.1f / %.1f", targetDegrees, currentDegrees);
        telemetry.addData("Turret target ticks", targetTicks);
        return outsideRange ? HIVE_OUT_OF_RANGE : "Tracking";
    }

    static double limitedTickOffset(double degrees, double ticksPerDegree) {
        double maxTicks = Math.floor(MAX_TURRET_DEGREES * Math.abs(ticksPerDegree));
        return Math.max(-maxTicks, Math.min(maxTicks, Math.round(degrees * ticksPerDegree)));
    }

    /** Allows a dashboard tuner to select the opening without simulating gamepad buttons. */
    protected boolean nectarSelected() { return nectarMode != null && nectarMode.get(); }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        started = false;
        if (turret != null) turret.setPower(0);
    }
}
