package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TuningFlywheelControlTest {
    @Test
    public void nectarBoostTracksPollenSettingAndReturnsToPollenSpeed() {
        assertEquals(1500, TuningFlywheelControl.targetForMode(1500, false, 2300), 0);
        assertEquals(1875, TuningFlywheelControl.targetForMode(1500, true, 2300), 0);
        assertEquals(2000, TuningFlywheelControl.targetForMode(1600, true, 2300), 0);
        assertEquals(1600, TuningFlywheelControl.targetForMode(1600, false, 2300), 0);
    }

    @Test
    public void nectarBoostRespectsFullSpeedAndKeepsZeroOff() {
        assertEquals(2300, TuningFlywheelControl.targetForMode(2000, true, 2300), 0);
        assertEquals(0, TuningFlywheelControl.targetForMode(0, true, 2300), 0);
    }

    @Test
    public void eitherEncoderSignProducesTheSameCorrection() {
        TuningFlywheelControl positive = new TuningFlywheelControl(2300);
        TuningFlywheelControl negative = new TuningFlywheelControl(2300);
        assertEquals(positive.power(1495, 1700, 0.02),
                negative.power(1495, -1700, 0.02), 0);
    }

    @Test
    public void raisingThenLoweringTheTargetChangesSpeedWithPositiveFeedbackReadings() {
        TuningFlywheelControl control = new TuningFlywheelControl(2300);
        double slower = settle(control, 1495, 0);
        double faster = settle(control, 1702, slower);
        double reduced = settle(control, 1495, faster);
        assertEquals(1495, slower, 20);
        assertEquals(1702, faster, 20);
        assertEquals(1495, reduced, 20);
        assertTrue(faster - slower > 150);
    }

    @Test public void teleOpSpinUpMatchesSwitchingHivesTwice() {
        for (double target : new double[]{1382.4, 1351, 1851.5}) {
            double first = speedAtThreeSeconds(target, false);
            double switched = speedAtThreeSeconds(target, true);
            assertEquals(target, first, 3);
            assertEquals(first, switched, 5);
        }
    }

    private double speedAtThreeSeconds(double target, boolean switchTwice) {
        TuningFlywheelControl control = TuningFlywheelControl.forTeleOp(2300);
        double speed = 0;
        for (int i = 0; i < 150; i++) {
            double requested = switchTwice && i >= 40 && i < 50 ? 1495 : target;
            double power = control.power(requested, -speed, 0.02);
            speed += (2300 * power - speed) * 0.08;
        }
        return speed;
    }

    @Test public void accelerationDoesNotBuildCorrectionButBallImpactsDo() {
        TuningFlywheelControl control = TuningFlywheelControl.forTeleOp(2300);
        double accelerating = control.power(1400, 1200, 0.02);
        for (int i = 0; i < 25; i++) {
            assertEquals(accelerating, control.power(1400, 1200, 0.02), 1e-9);
        }
        control.power(1400, 1400, 0.02);
        assertTrue(control.power(1400, 1200, 0.02) > accelerating);
        assertEquals(0, control.power(0, 1200, 0.02), 0);
        assertEquals(accelerating, control.power(1400, 1200, 0.02), 1e-9);
    }

    @Test public void belowTargetAfterTimeoutCanStillBuildCorrection() {
        TuningFlywheelControl control = TuningFlywheelControl.forTeleOp(2300);
        double initial = control.power(1400, 1250, 0.02);
        for (int i = 0; i < 55; i++) control.power(1400, 1250, 0.02);
        assertTrue(control.power(1400, 1250, 0.02) > initial);
    }

    private double settle(TuningFlywheelControl control, double target, double speed) {
        for (int i = 0; i < 200; i++) {
            double power = control.power(target, speed, 0.02);
            assertTrue(power >= 0 && power <= 1);
            speed += (2200 * power - speed) * 0.08;
        }
        return speed;
    }
}
