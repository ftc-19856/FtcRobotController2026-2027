package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Nonblocking startup motion for the flower linkage. */
final class FlowerIntake {
    static final double MIDPOINT_SECONDS = 0.30;
    static final int LIFT_STEPS = 8;
    static final double STEP_SECONDS = 0.10;

    private final Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private final boolean fromDown;
    private boolean starting;
    private int step;
    private boolean up = true;

    // Autos without flower pickups can also run without a configured servo.
    static FlowerIntake raiseIfPresent(HardwareMap hardwareMap) {
        return new FlowerIntake(hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER_INTAKE_SERVO));
    }

    // Auto INIT still raises through the midpoint and keeps the fast pickup wiggle.
    FlowerIntake(Servo servo) {
        this(servo, false);
    }

    static FlowerIntake startTeleOp(Servo servo) {
        // The unpowered mechanism falls down during INIT. Establish that endpoint
        // before enabling PWM, regardless of the servo's last commanded position.
        return new FlowerIntake(servo, true);
    }

    private FlowerIntake(Servo servo, boolean fromDown) {
        this.servo = servo;
        this.fromDown = fromDown;
        if (servo == null) return;
        starting = true;
        step = fromDown ? 0 : LIFT_STEPS / 2;
        commandStep();
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
        timer.reset();
    }

    void update() {
        if (starting) advance(timer.seconds());
    }

    void advance(double elapsedSinceCommand) {
        if (!starting || elapsedSinceCommand < (fromDown ? STEP_SECONDS : MIDPOINT_SECONDS)) return;
        int target = up ? LIFT_STEPS : 0;
        if (step == target) return;
        // Never skip intermediate positions, even if the control loop stalls.
        step = fromDown ? step + Integer.compare(target, step) : target;
        commandStep();
        timer.reset();
        // If RT interrupted the lift, resume through the same steps on the next raise.
        if (!fromDown || step == LIFT_STEPS) starting = false;
    }

    void setUp(boolean requestedUp) {
        if (requestedUp == up) return;
        up = requestedUp;
        if (!starting && servo != null) {
            step = up ? LIFT_STEPS : 0;
            commandStep();
        }
    }

    boolean raising() { return starting && up; }

    private void commandStep() {
        double down = RobotConfig.FLOWER_INTAKE_DOWN;
        servo.setPosition(down + (RobotConfig.FLOWER_INTAKE_UP - down) * step / LIFT_STEPS);
    }
}
