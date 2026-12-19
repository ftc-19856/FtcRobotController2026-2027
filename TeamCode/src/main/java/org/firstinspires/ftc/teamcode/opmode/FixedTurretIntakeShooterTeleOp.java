package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive.WheelPowers;
import org.firstinspires.ftc.teamcode.util.Toggle;
import org.firstinspires.ftc.teamcode.util.ShooterVelocity;

/** Selectable drive reference with toggleable intake/shooter and a fixed turret. */
@TeleOp(name = "Fixed Turret Intake Shooter", group = "Competition")
public final class FixedTurretIntakeShooterTeleOp extends OpMode {
    public static final double INTAKE_POWER = -1.0;
    public static final double TURRET_HOLD_POWER = 0.2;

    private DcMotor intake;
    private MecanumDrive drive;
    private TeleOpDriveMode driveMode;
    private ShooterVelocity shooter;
    private DcMotor turret;
    private Servo blocker;
    private TeleOpBlocker feed;
    private Toggle intakeToggle;
    private Toggle shooterToggle;
    private int turretHoldTicks;
    private boolean running;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        running = false;
        // Prepare hardware during INIT; only zero motor power is commanded.
        drive = new MecanumDrive(hardwareMap);
        driveMode = new TeleOpDriveMode(gamepad1);
        intake = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR);
        shooter = new ShooterVelocity(hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_MOTOR));
        turret = hardwareMap.get(DcMotor.class, RobotConfig.TURRET_MOTOR);
        blocker = hardwareMap.get(Servo.class, RobotConfig.BLOCKER_SERVO);

        intake.setPower(0);
        turret.setPower(0);
        // Match the -1 intake direction in the user's working test.
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        init_loop();
    }

    @Override
    public void init_loop() {
        driveMode.selectDuringInit(gamepad1, telemetry);
        if (driveMode.fieldCentric()) telemetry.addLine("Face forward before START.");
        telemetry.addLine("X intake | Y shooter | Hold A to feed at speed");
        telemetry.update();
    }

    @Override
    public void start() {
        drive.resetYaw();
        // Sample buttons and the turret position at START, not during INIT.
        intakeToggle = new Toggle(false, gamepad1.x);
        shooterToggle = new Toggle(false, gamepad1.y);
        feed = new TeleOpBlocker();
        setBlocker(false);
        turretHoldTicks = turret.getCurrentPosition();
        turret.setTargetPosition(turretHoldTicks);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_HOLD_POWER);
        // Intake and shooter start off; X and Y independently toggle them.
        running = true;
    }

    @Override
    public void loop() {
        if (!running) return;
        WheelPowers powers = driveMode.driveWithImu(drive, gamepad1);
        intakeToggle.update(gamepad1.x);
        shooterToggle.update(gamepad1.y);
        intake.setPower(intakeToggle.get() ? INTAKE_POWER : 0);
        shooter.setEnabled(shooterToggle.get());
        turret.setPower(TURRET_HOLD_POWER);
        double actual = shooter.actualTicksPerSecond();
        boolean open = feed.shouldOpen(gamepad1.a, Math.abs(shooter.targetTicksPerSecond()),
                actual, getRuntime());
        setBlocker(open);

        telemetry.addData("Drive", driveMode.name());
        telemetry.addLine("Hold A to feed at speed | Release A to block");
        telemetry.addLine("X: intake toggle | Y: shooter toggle");
        telemetry.addData("Yaw (rad)", "%.3f", drive.getYawRadians());
        telemetry.addData("Drive FL/FR", "%.2f / %.2f", powers.frontLeftMotor, powers.frontRightMotor);
        telemetry.addData("Drive BL/BR", "%.2f / %.2f", powers.backLeft, powers.backRight);
        telemetry.addData("Intake", intakeToggle.get() ? "ON" : "OFF");
        telemetry.addData("Shooter", shooterToggle.get() ? "ON" : "OFF");
        shooter.addTelemetry(telemetry, actual);
        telemetry.addData("Blocker", open ? "Open" : gamepad1.a ? "Waiting for wheel speed, hold A" : "Closed");
        telemetry.addData("Turret hold / actual ticks", "%d / %d",
                turretHoldTicks, turret.getCurrentPosition());
        telemetry.addData("Blocker target", blocker.getPosition());
        telemetry.update();
    }

    private void setBlocker(boolean open) {
        blocker.setPosition(open ? ShooterSize.blockerOpenPosition()
                : ShooterSize.blockerBlockedPosition(false));
        if (blocker instanceof ServoImplEx) ((ServoImplEx) blocker).setPwmEnable();
    }

    @Override
    public void stop() {
        boolean wasRunning = running;
        running = false;
        if (drive != null) drive.stop();
        if (intake != null) intake.setPower(0);
        if (shooter != null) shooter.stop();
        if (turret != null) turret.setPower(0);
        // Cancelling INIT must not reposition the servo.
        if (wasRunning && blocker != null) setBlocker(false);
    }
}
