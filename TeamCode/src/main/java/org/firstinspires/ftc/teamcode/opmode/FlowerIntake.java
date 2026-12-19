package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Routes the first move through the middle of the linkage's intended travel. */
final class FlowerIntake {
    static final double MIDPOINT = (RobotConfig.FLOWER_INTAKE_DOWN + RobotConfig.FLOWER_INTAKE_UP) / 2;
    static final double MIDPOINT_SECONDS = 0.30;

    private final Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean movingToMiddle;
    private boolean up = true;

    // Autos without flower pickups can also run without a configured servo.
    static FlowerIntake raiseIfPresent(HardwareMap hardwareMap) {
        return new FlowerIntake(hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO));
    }

    FlowerIntake(Servo servo) {
        this.servo = servo;
        if (servo == null) return;
        // Servo.getPosition() only reports the previous command. At power-up the
        // mechanism may physically be down, even if the last command was up.
        servo.setPosition(MIDPOINT);
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
        timer.reset();
        movingToMiddle = true;
    }

    void update() {
        if (movingToMiddle && timer.seconds() >= MIDPOINT_SECONDS) {
            movingToMiddle = false;
            commandEndpoint();
        }
    }

    void setUp(boolean requestedUp) {
        if (requestedUp == up) return;
        up = requestedUp;
        if (!movingToMiddle) commandEndpoint();
    }

    private void commandEndpoint() {
        if (servo != null) servo.setPosition(up ? RobotConfig.FLOWER_INTAKE_UP : RobotConfig.FLOWER_INTAKE_DOWN);
    }
}
