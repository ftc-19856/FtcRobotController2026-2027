package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive.WheelPowers;
import org.firstinspires.ftc.teamcode.util.Toggle;

@TeleOp(name = "Starter TeleOp", group = "Competition")
public final class StarterTeleOp extends OpMode {
    private MecanumDrive drive;
    private TeleOpDriveMode driveMode;
    private DcMotorEx intake;
    private final Toggle intakeToggle = new Toggle(false);

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        drive = new MecanumDrive(hardwareMap);
        driveMode = new TeleOpDriveMode(gamepad1);
        try {
            intake = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR);
            intake.setPower(0);
        } catch (IllegalArgumentException exception) {
            intake = null;
            telemetry.addLine("Warning: intake motor is not configured");
        }
        driveMode.selectDuringInit(gamepad1, telemetry);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        driveMode.selectDuringInit(gamepad1, telemetry);
        if (driveMode.fieldCentric()) telemetry.addLine("Face forward before START.");
        telemetry.update();
    }

    @Override
    public void start() {
        drive.resetYaw();
    }

    @Override
    public void loop() {
        WheelPowers powers = driveMode.driveWithImu(drive, gamepad1);

        intakeToggle.update(gamepad1.a);
        if (intake != null) {
            intake.setPower(intakeToggle.get() ? 1.0 : 0.0);
        }

        telemetry.addData("Drive", driveMode.name());
        telemetry.addData("Yaw (rad)", "%.3f", drive.getYawRadians());
        telemetry.addData("Drive FL/FR", "%.2f / %.2f",
                powers.frontLeftMotor, powers.frontRightMotor);
        telemetry.addData("Drive BL/BR", "%.2f / %.2f",
                powers.backLeft, powers.backRight);
        telemetry.addData("Intake", intake == null ? "not configured"
                : (intakeToggle.get() ? "on" : "off"));
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        if (intake != null) {
            intake.setPower(0);
        }
    }
}
