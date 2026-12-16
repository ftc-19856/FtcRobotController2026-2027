package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;

@Configurable
@TeleOp(name = "Blue Pedro Turret TeleOp", group = "Competition")
public final class BluePedroTurretTeleOp extends AlliancePedroTurretTeleOp {
    // Linear fit to the six selected Panels pollen settings at 26.9–49.9 inches.
    private static final double POLLEN_SPEED_INTERCEPT_PERCENT = 52.992;
    private static final double POLLEN_SPEED_POINTS_PER_INCH = 0.19114;

    public BluePedroTurretTeleOp() {
        super("Blue", new BlueAlliancePaths().start, 83, 83, 55);
    }

    @Override
    protected double pollenSpeedTarget(double distance) {
        if (!Double.isFinite(distance) || hiveY() != 83 || nectarSelected()) {
            return super.pollenSpeedTarget(distance);
        }
        double percent = POLLEN_SPEED_INTERCEPT_PERCENT + POLLEN_SPEED_POINTS_PER_INCH * distance;
        percent = Math.max(0, Math.min(100, percent));
        return TuningFlywheelControl.FULL_SPEED_TICKS_PER_SECOND * percent / 100;
    }
}
