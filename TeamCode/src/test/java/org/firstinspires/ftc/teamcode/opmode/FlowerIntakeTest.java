package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConfig.FLOWER_INTAKE_DOWN;
import static org.firstinspires.ftc.teamcode.RobotConfig.FLOWER_INTAKE_UP;
import static org.junit.Assert.*;

public class FlowerIntakeTest {
    private static final double MIDPOINT = (FLOWER_INTAKE_DOWN + FLOWER_INTAKE_UP) / 2;
    private final boolean originalUp = FlowerIntake.store.flowerUp();

    @Before public void defaultToUp() { FlowerIntake.store.saveFlowerUp(true); }
    @After public void restoreTarget() { FlowerIntake.store.saveFlowerUp(originalUp); }

    private static Servo recordPositions(List<Double> commands) {
        return (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[] {Servo.class}, (proxy, method, args) -> {
                    if (!method.getName().equals("setPosition")) throw new AssertionError(method);
                    commands.add((double) args[0]);
                    return null;
                });
    }

    @Test public void flowerServoShiftsBothEndpoints90DegreesTowardHigherPulses() {
        List<PwmRange> ranges = new ArrayList<>();
        List<Double> positions = new ArrayList<>();
        Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class, PwmControl.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPwmRange":
                            assertTrue(positions.isEmpty());
                            ranges.add((PwmRange) args[0]);
                            break;
                        case "setPosition":
                            positions.add((double) args[0]);
                            break;
                        case "setPwmEnable":
                            break;
                        default:
                            throw new AssertionError(method);
                    }
                    return null;
                });
        FlowerIntake flower = FlowerIntake.startTeleOp(servo);
        flower.advance(0.30);
        flower.setUp(false);
        flower.advance(0.30);

        assertEquals(1, ranges.size());
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_UP, MIDPOINT, FLOWER_INTAKE_DOWN),
                positions);
        PwmRange range = ranges.get(0);
        assertEquals(PwmRange.defaultRange, range);
        double pulseSpan = range.usPulseUpper - range.usPulseLower;
        double upPulse = range.usPulseLower + pulseSpan * positions.get(1);
        double downPulse = range.usPulseLower + pulseSpan * positions.get(3);
        double previousUpPulse = 2400 + (30 + 100 - 15 - 360) / 0.90;
        double previousDownPulse = previousUpPulse - 225 / 0.90;
        assertEquals(90, (upPulse - previousUpPulse) * 0.90, 1e-6);
        assertEquals(90, (downPulse - previousDownPulse) * 0.90, 1e-6);
        assertEquals(225, (upPulse - downPulse) * 0.90, 1e-6);
    }

    @Test public void autonomousKeepsItsMidpointAndFastWiggle() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake auto = new FlowerIntake(recordPositions(positions));
        auto.advance(0.29);
        assertEquals(Arrays.asList(MIDPOINT), positions);
        auto.advance(0.30);
        auto.advance(0.60);
        auto.setUp(false);
        auto.setUp(true);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_UP, FLOWER_INTAKE_DOWN, FLOWER_INTAKE_UP),
                positions);
    }

    @Test public void teleOpMatchesAutoStartupWithoutAFullDownCommand() {
        List<Double> telePositions = new ArrayList<>();
        List<Double> autoPositions = new ArrayList<>();
        FlowerIntake tele = FlowerIntake.startTeleOp(recordPositions(telePositions));
        FlowerIntake auto = new FlowerIntake(recordPositions(autoPositions));
        assertTrue(tele.moving());
        assertEquals(MIDPOINT, tele.commandedPosition(), 0);
        tele.advance(0.29);
        auto.advance(0.29);
        assertEquals(Arrays.asList(MIDPOINT), telePositions);
        tele.advance(0.30);
        auto.advance(0.30);
        tele.advance(2);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_UP), telePositions);
        assertEquals(autoPositions, telePositions);
        assertEquals(FLOWER_INTAKE_UP, tele.commandedPosition(), 0);
        assertFalse(tele.moving());
    }

    @Test public void teleOpRoutesBothTriggerDirectionsThroughTheMiddle() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        flower.advance(0.3);
        flower.setUp(false);
        flower.setUp(false);
        flower.advance(0.29);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_UP, MIDPOINT), positions);
        flower.advance(0.3);
        flower.setUp(true);
        flower.advance(1);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_UP, MIDPOINT, FLOWER_INTAKE_DOWN, MIDPOINT,
                FLOWER_INTAKE_UP), positions);
    }

    @Test public void latestTriggerSelectionWinsDuringTheMidpointWait() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        flower.setUp(false);
        flower.advance(0.3);
        flower.setUp(true);
        flower.setUp(false);
        flower.advance(0.3);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_DOWN, MIDPOINT, FLOWER_INTAKE_DOWN),
                positions);
    }

    @Test public void teleOpRestoresTheAutoTargetAndKeepsTheNextDriverSelection() {
        FlowerIntake auto = new FlowerIntake(recordPositions(new ArrayList<>()));
        auto.advance(0.30);
        auto.setUp(false);
        List<Double> positions = new ArrayList<>();
        FlowerIntake tele = FlowerIntake.startTeleOp(recordPositions(positions));
        assertFalse(tele.targetUp());
        tele.advance(0.3);
        assertEquals(Arrays.asList(MIDPOINT, FLOWER_INTAKE_DOWN), positions);

        // A stop while passing through midpoint must remember the destination.
        tele.setUp(true);
        assertTrue(tele.moving());
        FlowerIntake restarted = FlowerIntake.startTeleOp(recordPositions(positions));
        assertTrue(restarted.targetUp());
        restarted.advance(0.3);
        assertEquals(FLOWER_INTAKE_UP, restarted.commandedPosition(), 0);
    }

    @Test public void autoAlwaysRaisesAtInitEvenIfTeleOpFinishedDown() {
        FlowerIntake tele = FlowerIntake.startTeleOp(recordPositions(new ArrayList<>()));
        tele.setUp(false);
        tele.advance(0.3);
        assertFalse(FlowerIntake.store.flowerUp());
        FlowerIntake auto = new FlowerIntake(recordPositions(new ArrayList<>()));
        auto.advance(0.3);
        assertEquals(FLOWER_INTAKE_UP, auto.commandedPosition(), 0);
        assertTrue(FlowerIntake.store.flowerUp());
    }

    @Test public void missingOptionalServoSendsNoCommands() {
        FlowerIntake.store.saveFlowerUp(false);
        new FlowerIntake(null);
        FlowerIntake flower = FlowerIntake.startTeleOp(null);
        flower.setUp(true);
        flower.update();
        assertFalse(FlowerIntake.store.flowerUp());
        assertFalse(flower.moving());
        assertTrue(Double.isNaN(flower.commandedPosition()));
    }
}
