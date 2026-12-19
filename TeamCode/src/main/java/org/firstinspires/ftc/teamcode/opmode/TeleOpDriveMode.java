package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Toggle;

/** Driver 1 selects the stick reference during INIT. Each run starts robot-centric. */
final class TeleOpDriveMode {
    private final Toggle fieldCentric;

    TeleOpDriveMode(Gamepad gamepad) {
        fieldCentric = new Toggle(false, gamepad.left_stick_button);
    }

    void selectDuringInit(Gamepad gamepad, Telemetry telemetry) {
        fieldCentric.update(gamepad.left_stick_button);
        telemetry.addData("Drive (click left stick to toggle)", name());
    }

    boolean fieldCentric() { return fieldCentric.get(); }

    String name() { return fieldCentric() ? "Field-centric" : "Robot-centric"; }

    MecanumDrive.WheelPowers driveWithImu(MecanumDrive drive, Gamepad gamepad) {
        double forward = -gamepad.left_stick_y;
        double right = gamepad.left_stick_x;
        double turn = gamepad.right_stick_x;
        return fieldCentric() ? drive.driveFieldCentric(forward, right, turn)
                : drive.driveRobotCentric(forward, right, turn);
    }
}
