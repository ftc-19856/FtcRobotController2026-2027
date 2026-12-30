package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.opmode.TurretHoming.State.*;
import static org.junit.Assert.*;

public class TurretHomingTest {
    private static final double SCALE = 377.0 / 90.0;
    private final Motor motor = new Motor();
    private final List<String> log = new ArrayList<>();
    private final TurretHoming home =
            new TurretHoming(motor.device, RobotConfig.TURRET_STANDOFF_DEGREES, log::add);

    @Before public void clearZero() { TurretZero.forget(); }
    @After public void resetZero() { TurretZero.forget(); }

    @Test public void verifiesCounterclockwiseStopAndSavesCenterAfterSettling() {
        TurretZero.set(120);
        motor.position = 100;
        home.start(0, SCALE);
        assertEquals(SEEKING, home.state());
        assertEquals(0.32, motor.power, 0);

        motor.position = 513;
        home.update(0.10);
        home.update(0.32);
        assertEquals(0.38, motor.power, 0);
        home.update(0.46);
        assertEquals(BACKING_OFF, home.state());
        assertEquals(471, motor.target);
        assertEquals(0.29, motor.power, 0);
        assertEquals(DcMotor.RunMode.RUN_TO_POSITION, motor.mode);

        verifyStop(0.82);
        assertEquals(CENTERING, home.state());
        assertEquals(100, motor.target);
        assertEquals(0.29, motor.power, 0);
        assertEquals(120, TurretZero.atStart(100, SCALE));
        assertTrue(home.blocksShooting());

        motor.position = 102;
        home.update(1.30);
        home.update(1.40);
        assertEquals(READY, home.state());
        assertEquals(0, motor.power, 0);
        assertEquals(100, TurretZero.atStart(motor.position, SCALE));
        assertFalse(home.blocksShooting());
    }

    @Test public void canStartAtTheStandoff() {
        startOnStop();
        verifyStop(0.76);
        motor.position = 100;
        home.update(1.20);
        home.update(1.30);
        assertEquals(READY, home.state());
        assertEquals(100, TurretZero.atStart(motor.position, SCALE));
    }

    @Test public void canReachTheStandoffFromTheNewClockwiseLimit() {
        motor.position = 100 - (int) Math.floor(180 * SCALE);
        home.start(0, SCALE);
        motor.position = 513;
        home.update(1.10);
        home.update(1.34);
        home.update(1.47);
        assertEquals(BACKING_OFF, home.state());
        assertEquals(471, motor.target);
    }

    @Test public void handsOffToLiveAimAfterVerifyingTheStandoff() {
        TurretZero.set(120);
        startOnStop();
        verifyStop(0.76, true);

        assertEquals(READY, home.state());
        assertEquals(471, motor.target); // The only position command was the verification backoff.
        assertEquals(513, motor.position);
        assertEquals(0, motor.power, 0);
        assertEquals(100, TurretZero.atStart(motor.position, SCALE));
        assertFalse(home.blocksShooting());
    }

    @Test public void stationaryEncoderCannotProduceAFalseHome() {
        TurretZero.set(110);
        startOnStop();
        home.update(1.64);
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);
        assertEquals(110, TurretZero.atStart(100, SCALE));
        assertTrue(home.blocksShooting());
        assertTrue(log.get(log.size() - 1).contains("FAILED in BACKING_OFF at 513 ticks, target 471"));
    }

    @Test public void obstructionBeforeTheRepeatContactCancelsHoming() {
        startOnStop();
        motor.position = 471;
        home.update(0.40);
        home.update(0.48);
        motor.position = 480;
        home.update(0.60);
        home.update(0.85);
        home.update(0.99);
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);
        assertFalse(TurretZero.known(100, SCALE));
    }

    @Test public void movementDuringTheHigherPowerCheckKeepsSeeking() {
        motor.position = 100;
        home.start(0, SCALE);
        home.update(0.22);
        assertEquals(0.38, motor.power, 0);
        motor.position = 108;
        home.update(0.28);
        assertEquals(SEEKING, home.state());
        assertEquals(0.32, motor.power, 0);
        assertFalse(TurretZero.known(100, SCALE));

        motor.position = 513;
        home.update(0.60);
        home.update(0.82);
        home.update(0.96);
        assertEquals(BACKING_OFF, home.state());
        assertEquals(471, motor.target);
    }

    @Test public void unexpectedDirectionOrExcessTravelStopsTheMotor() {
        home.start(0, SCALE);
        motor.position = -15;
        home.update(0.10);
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);

        home.start(0.20, SCALE);
        motor.position = 1400;
        home.update(0.30);
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);
    }

    @Test public void timeLimitAndStopBothLeaveTheMotorUnpowered() {
        home.start(0, SCALE);
        home.update(5.10);
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);

        home.start(6, SCALE);
        home.cancel();
        assertEquals(FAILED, home.state());
        assertEquals(0, motor.power, 0);
    }

    private void startOnStop() {
        motor.position = 513;
        home.start(0, SCALE);
        home.update(0.23);
        home.update(0.36);
        assertEquals(BACKING_OFF, home.state());
    }

    private void verifyStop(double contactTime) {
        verifyStop(contactTime, false);
    }

    private void verifyStop(double contactTime, boolean handOffToAim) {
        motor.position = 471;
        home.update(contactTime - 0.30);
        home.update(contactTime - 0.22);
        assertEquals(VERIFYING, home.state());
        motor.position = 513;
        home.update(contactTime);
        home.update(contactTime + 0.23);
        assertTrue(home.blocksShooting());
        home.update(contactTime + 0.37, handOffToAim);
    }

    private static final class Motor {
        int position;
        int target;
        double power;
        DcMotor.RunMode mode;

        final DcMotor device = (DcMotor) Proxy.newProxyInstance(DcMotor.class.getClassLoader(),
                new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "getCurrentPosition": return position;
                        case "setPower": power = (double) args[0]; break;
                        case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                        case "setTargetPosition": target = (int) args[0]; break;
                        case "setZeroPowerBehavior": break;
                        default: throw new AssertionError(method);
                    }
                    return null;
                });
    }
}
