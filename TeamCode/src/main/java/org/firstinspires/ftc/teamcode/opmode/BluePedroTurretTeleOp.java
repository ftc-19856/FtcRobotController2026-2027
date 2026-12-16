package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;

@Configurable
@TeleOp(name = "Blue Pedro Turret TeleOp", group = "Competition")
public final class BluePedroTurretTeleOp extends AlliancePedroTurretTeleOp {
    // Tested Panels pollen settings for hive (83, 83).
    private static final double[] DISTANCES = {26.9, 30.9, 33.2, 38.7, 43.0, 49.9};
    private static final double[] SPEED_PERCENT = {59, 57.5, 59, 61, 62, 62};

    public BluePedroTurretTeleOp() {
        super("Blue", new BlueAlliancePaths().start, 83, 83, 55);
    }

    @Override
    protected double pollenSpeedTarget(double distance) {
        if (!Double.isFinite(distance) || hiveY() != 83 || nectarSelected()) {
            return super.pollenSpeedTarget(distance);
        }
        return TuningFlywheelControl.FULL_SPEED_TICKS_PER_SECOND * distancePercent(distance) / 100;
    }

    private static double distancePercent(double distance) {
        for (int i = 1; i < DISTANCES.length; i++) {
            if (distance <= DISTANCES[i]) {
                double weight = fraction(distance, DISTANCES[i - 1], DISTANCES[i]);
                return SPEED_PERCENT[i - 1] + weight * (SPEED_PERCENT[i] - SPEED_PERCENT[i - 1]);
            }
        }
        return SPEED_PERCENT[SPEED_PERCENT.length - 1];
    }

    private static double fraction(double value, double start, double end) {
        return Math.max(0, Math.min(1, (value - start) / (end - start)));
    }
}
