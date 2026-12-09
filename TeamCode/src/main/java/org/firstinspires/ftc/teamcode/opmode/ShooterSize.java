package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.RobotConfig;

/** Selects the shooter opening without commanding the servo during INIT. */
@Configurable
public final class ShooterSize {
    // Calibrate these in Panels; the missing original class supplied no positions.
    // An unset or invalid value leaves the servo at its last commanded position.
    public static double POLLEN_POSITION = -1;
    public static double NECTAR_POSITION = -1;

    private final Servo servo;

    public ShooterSize(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, RobotConfig.SHOOTER_SIZE_SERVO);
    }

    public boolean connected() {
        return servo != null;
    }

    /** Called after START by the existing pollen/nectar toggle. */
    public void set(boolean nectar) {
        double position = nectar ? NECTAR_POSITION : POLLEN_POSITION;
        if (servo != null && Double.isFinite(position) && position >= 0 && position <= 1) {
            servo.setPosition(position);
        }
    }
}
