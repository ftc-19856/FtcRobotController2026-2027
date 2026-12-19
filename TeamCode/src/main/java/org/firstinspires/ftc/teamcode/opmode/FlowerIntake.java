package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Both Auto and TeleOp acquire the flower arm at the middle of its travel. */
final class FlowerIntake {
    static final double MIDPOINT_SECONDS = 0.30;
    private static final double MIDPOINT =
            (RobotConfig.FLOWER_INTAKE_DOWN + RobotConfig.FLOWER_INTAKE_UP) / 2;

    private final Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private final boolean routeTogglesThroughMiddle;
    private boolean movingToMiddle;
    private boolean up = true;
    private double commandedPosition = Double.NaN;

    static FlowerIntake raiseIfPresent(HardwareMap hardwareMap) {
        return new FlowerIntake(hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO));
    }

    FlowerIntake(Servo servo) {
        this(servo, false);
    }

    static FlowerIntake startTeleOp(Servo servo) {
        return new FlowerIntake(servo, true);
    }

    private FlowerIntake(Servo servo, boolean routeTogglesThroughMiddle) {
        this.servo = servo;
        this.routeTogglesThroughMiddle = routeTogglesThroughMiddle;
        if (servo == null) return;
        // The arm can sag while unpowered. Its last command cannot tell us how far.
        // Use the same first target that raises the arm successfully in autonomous.
        moveToMiddle();
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
    }

    private void moveToMiddle() {
        command(MIDPOINT);
        movingToMiddle = true;
        timer.reset();
    }

    void update() {
        if (movingToMiddle) advance(timer.seconds());
    }

    void advance(double elapsedSinceCommand) {
        if (!movingToMiddle || elapsedSinceCommand < MIDPOINT_SECONDS) return;
        movingToMiddle = false;
        commandEndpoint();
    }

    void setUp(boolean requestedUp) {
        if (requestedUp == up) return;
        up = requestedUp;
        // An early trigger press changes the destination of the pending move.
        if (servo == null || movingToMiddle) return;
        if (routeTogglesThroughMiddle) moveToMiddle();
        else commandEndpoint(); // Preserve autonomous's fast contact wiggle.
    }

    boolean moving() { return movingToMiddle; }
    double commandedPosition() { return commandedPosition; }

    private void commandEndpoint() {
        command(up ? RobotConfig.FLOWER_INTAKE_UP : RobotConfig.FLOWER_INTAKE_DOWN);
    }

    private void command(double position) {
        servo.setPosition(position);
        commandedPosition = position;
    }
}
