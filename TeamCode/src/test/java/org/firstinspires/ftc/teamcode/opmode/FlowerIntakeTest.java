package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.Servo;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

import static org.junit.Assert.*;

public class FlowerIntakeTest {
    private static Servo recordPositions(List<Double> commands) {
        return (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[] {Servo.class}, (proxy, method, args) -> {
                    if (!method.getName().equals("setPosition")) throw new AssertionError(method);
                    commands.add((double) args[0]);
                    return null;
                });
    }

    @Test public void autonomousKeepsItsMidpointAndFastWiggle() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake auto = new FlowerIntake(recordPositions(positions));
        auto.advance(0.29);
        assertEquals(Arrays.asList(0.5), positions);
        auto.advance(0.30);
        auto.advance(0.60);
        auto.setUp(false);
        auto.setUp(true);
        assertEquals(Arrays.asList(0.5, 1.0, 0.0, 1.0), positions);
    }

    @Test public void teleOpMatchesAutoStartupWithoutAFullDownCommand() {
        List<Double> telePositions = new ArrayList<>();
        List<Double> autoPositions = new ArrayList<>();
        FlowerIntake tele = FlowerIntake.startTeleOp(recordPositions(telePositions));
        FlowerIntake auto = new FlowerIntake(recordPositions(autoPositions));
        assertTrue(tele.moving());
        assertEquals(0.5, tele.commandedPosition(), 0);
        tele.advance(0.29);
        auto.advance(0.29);
        assertEquals(Arrays.asList(0.5), telePositions);
        tele.advance(0.30);
        auto.advance(0.30);
        tele.advance(2);
        assertEquals(Arrays.asList(0.5, 1.0), telePositions);
        assertEquals(autoPositions, telePositions);
        assertEquals(1.0, tele.commandedPosition(), 0);
        assertFalse(tele.moving());
    }

    @Test public void teleOpRoutesBothTriggerDirectionsThroughTheMiddle() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        flower.advance(0.3);
        flower.setUp(false);
        flower.setUp(false);
        flower.advance(0.29);
        assertEquals(Arrays.asList(0.5, 1.0, 0.5), positions);
        flower.advance(0.3);
        flower.setUp(true);
        flower.advance(1);
        assertEquals(Arrays.asList(0.5, 1.0, 0.5, 0.0, 0.5, 1.0), positions);
    }

    @Test public void latestTriggerSelectionWinsDuringTheMidpointWait() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        flower.setUp(false);
        flower.advance(0.3);
        flower.setUp(true);
        flower.setUp(false);
        flower.advance(0.3);
        assertEquals(Arrays.asList(0.5, 0.0, 0.5, 0.0), positions);
    }

    @Test public void missingOptionalServoSendsNoCommands() {
        FlowerIntake flower = FlowerIntake.startTeleOp(null);
        flower.setUp(false);
        flower.update();
        assertFalse(flower.moving());
        assertTrue(Double.isNaN(flower.commandedPosition()));
    }
}
