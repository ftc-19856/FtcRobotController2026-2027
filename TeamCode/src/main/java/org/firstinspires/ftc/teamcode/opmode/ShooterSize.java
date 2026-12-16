package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.RobotConfig;

/** Selects the shooter opening without commanding the servo during INIT. */
public final class ShooterSize {
    private static final double POLLEN_POSITION = 0.38;
    private static final double NECTAR_POSITION = 0.70;

    private final Servo servo;

    public ShooterSize(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, RobotConfig.SHOOTER_SIZE_SERVO);
    }

    public boolean connected() {
        return servo != null;
    }

    static double blockerBlockedPosition(boolean nectar) {
        return FixedTurretIntakeShooterTeleOp.BLOCKER_BLOCKED_POSITION + (nectar ? 0.02 : 0);
    }

    /** Called after START by the existing pollen/nectar toggle. */
    public void set(boolean nectar) {
        double position = nectar ? NECTAR_POSITION : POLLEN_POSITION;
        if (servo != null && Double.isFinite(position) && position >= 0 && position <= 1) {
            servo.setPosition(position);
        }
    }
}
