package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "TestITS", group = "Tests")
public class TestIntakeTransferShooter extends OpMode {
    private FlowerIntake flower;
    DcMotor i;
    DcMotor s;

    @Override
    public void init() {
        flower = FlowerIntake.raiseIfPresent(hardwareMap);
        i = hardwareMap.get(DcMotor.class, "intake");
        s = hardwareMap.get(DcMotor.class, "shooter");

    }

    @Override
    public void init_loop() {
        flower.update();
    }

    @Override
    public void loop() {
        flower.update();
        i.setPower(-1);
        s.setPower(-1);
    }
}
