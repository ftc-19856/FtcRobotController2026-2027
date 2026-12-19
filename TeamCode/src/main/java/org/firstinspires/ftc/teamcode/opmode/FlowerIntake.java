package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** The servo holds its INIT target until a pickup explicitly lowers it. */
final class FlowerIntake {
    private FlowerIntake() { }

    // Keep autos that don't collect from flowers usable on robots without this servo.
    static void raiseIfPresent(HardwareMap hardwareMap) {
        Servo servo = hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO);
        if (servo != null) raise(servo);
    }

    static void raise(Servo servo) {
        servo.setPosition(RobotConfig.FLOWER_INTAKE_UP);
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
    }
}
