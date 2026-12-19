package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;
import org.firstinspires.ftc.teamcode.pedro.RedAlliancePaths;
import org.junit.Test;

public class PollenShotSpeedTest {
    private static final double FULL = TuningFlywheelControl.FULL_SPEED_TICKS_PER_SECOND;
    private static final double REDUCTION = FULL * RobotConfig.PEDRO_SHOOTER_REDUCTION_PERCENT / 100.0;

    @Test public void blueStartingCellUsesTheFittedTrialModel() {
        // The fit from the Panels pollen trials: 52.992% + 0.19114% per inch.
        for (double d : new double[] {26.9, 37.2, 49.9}) {
            assertEquals(FULL * (52.992 + 0.19114 * d) / 100, PollenShotSpeed.target(83, 83, d, false), 1e-9);
        }
        assertEquals(FULL, PollenShotSpeed.target(83, 83, 1000, false), 1e-9);
    }

    @Test public void everyOtherShotUsesSpeedForDistanceLessTheReduction() {
        for (double d : new double[] {20, 37.2, 45, Double.NaN}) {
            double fallback = TuningFlywheelControl.speedForDistance(d) - REDUCTION;
            assertEquals(fallback, PollenShotSpeed.target(83, 55, d, false), 1e-9);
            assertEquals(fallback, PollenShotSpeed.target(57, 57, d, false), 1e-9);
            assertEquals(fallback, PollenShotSpeed.target(57, 83, d, false), 1e-9);
            // NECTAR at the fitted CELL still uses the fallback, as Blue TeleOp did.
            assertEquals(fallback, PollenShotSpeed.target(83, 83, d, true), 1e-9);
        }
    }

    @Test public void autosRunTheTeamsHandTunedSpeed() {
        // 59% set in Shoot Leave Park, less the 3% Pedro reduction AutoShooter applies.
        assertEquals(56, PollenShotSpeed.AUTO_POLLEN_PERCENT, 1e-9);
        assertEquals(FULL * 0.56, PollenShotSpeed.autoTarget(), 1e-9);
        // AutoShooter subtracts the Pedro reduction from what it is given.
        assertEquals(PollenShotSpeed.autoTarget(), PollenShotSpeed.forAutoShooter() - REDUCTION, 1e-9);
        assertEquals(0.59 * FULL, PollenShotSpeed.forAutoShooter(), 1e-9);
    }

    @Test public void wallShotsUseTheHigherTargetAfterAutoShooterReduction() {
        for (boolean blue : new boolean[]{true, false}) {
            assertEquals(1380, PollenShotSpeed.forWallPreload(blue) - REDUCTION, 1e-6);
        }
    }

    @Test public void wallTuningDoesNotChangeOtherShotsOrTheOtherAlliance() {
        double oldPercent = PollenShotSpeed.BLUE_WALL_PRELOAD_PERCENT;
        double originalRed = PollenShotSpeed.forWallPreload(false);
        double standard = PollenShotSpeed.forAutoShooter();
        try {
            PollenShotSpeed.BLUE_WALL_PRELOAD_PERCENT = 61;
            assertEquals(FULL * 0.61, PollenShotSpeed.forWallPreload(true) - REDUCTION, 1e-6);
            assertEquals(originalRed, PollenShotSpeed.forWallPreload(false), 1e-6);
            assertEquals(standard, PollenShotSpeed.forAutoShooter(), 1e-6);
        } finally {
            PollenShotSpeed.BLUE_WALL_PRELOAD_PERCENT = oldPercent;
        }
    }

    @Test public void teleOpSpeedsFromTheAutoShootingPoses() {
        Pose blue = new BlueAlliancePaths().shooting;
        assertEquals(60.1, PollenShotSpeed.target(83, 83, Math.hypot(83 - blue.x(), 83 - blue.y()), false) / FULL * 100, 0.1);
        Pose red = new RedAlliancePaths().shooting;
        assertEquals(58.7, PollenShotSpeed.target(57, 57, Math.hypot(57 - red.x(), 57 - red.y()), false) / FULL * 100, 0.1);
    }
}
