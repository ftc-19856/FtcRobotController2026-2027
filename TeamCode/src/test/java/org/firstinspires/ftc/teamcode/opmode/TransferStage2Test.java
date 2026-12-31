package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.assertEquals;

public class TransferStage2Test {
    private double current;
    private double power;
    private DcMotor.RunMode mode;
    private final DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
            DcMotorEx.class.getClassLoader(), new Class<?>[] {DcMotorEx.class}, (proxy, method, args) -> {
                switch (method.getName()) {
                    case "getCurrent": return current;
                    case "setPower": power = (double) args[0]; break;
                    case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                    case "setDirection":
                    case "setZeroPowerBehavior": break;
                    default: throw new AssertionError(method);
                }
                return null;
            });
    private final TransferStage2 stage = new TransferStage2(motor);

    @Test public void ignoresStartupCurrentAndIsolatedSpikes() {
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, mode);
        current = 5;
        intake(0.00);
        intake(0.18);
        intake(0.24);
        current = 1;
        intake(0.30);
        current = 5;
        intake(0.40);
        intake(0.50);
        assertEquals(0.65, power, 0);
        intake(0.54);
        assertEquals(0, power, 0);
    }

    @Test public void loadedStateSurvivesIntakeOffAndOnUntilOuttake() {
        loadStage();
        current = 0;
        stage.update(false, false, false, false, 1);
        intake(2);
        assertEquals(0, power, 0);
        stage.update(false, true, false, false, 3);
        assertEquals(-0.65, power, 0);
        intake(4);
        assertEquals(0.65, power, 0);
    }

    @Test public void shooterStartRearmsIntakeOnceWhileBlockerIsClosed() {
        loadStage();
        stage.update(true, false, true, false, 1.00);
        assertEquals(0.65, power, 0);
        stage.update(true, false, true, false, 1.25);
        stage.update(true, false, true, false, 1.40);
        assertEquals(0, power, 0);
        stage.update(true, false, true, false, 1.60);
        assertEquals(0, power, 0);
    }

    @Test public void openBlockerOverridesLoadWhileIntaking() {
        loadStage();
        stage.update(true, false, false, true, 1.00);
        stage.update(true, false, false, true, 2.00);
        assertEquals(0.65, power, 0);
        stage.update(false, false, true, true, 2.10);
        assertEquals(0, power, 0);
        intake(3);
        assertEquals(0.65, power, 0);
        stage.stop();
        assertEquals(0, power, 0);
    }

    private void loadStage() {
        current = 5;
        intake(0);
        intake(0.25);
        intake(0.40);
        assertEquals(0, power, 0);
    }

    private void intake(double now) {
        stage.update(true, false, false, false, now);
    }
}
