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

    @Test public void teleOpStartsDownAndNeverSkipsAStepEvenAfterALongLoop() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        assertTrue(flower.raising());
        flower.advance(0.09);
        assertEquals(Arrays.asList(0.0), positions);
        for (int i = 0; i < 8; i++) flower.advance(i == 2 ? 2.0 : 0.10);
        assertEquals(Arrays.asList(0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0), positions);
        assertFalse(flower.raising());
        flower.advance(1);
        assertEquals(9, positions.size());
        flower.setUp(false);
        assertEquals(0, positions.get(9), 0);
    }

    @Test public void earlyTriggerReversesThenResumesTheInitialLift() {
        List<Double> positions = new ArrayList<>();
        FlowerIntake flower = FlowerIntake.startTeleOp(recordPositions(positions));
        flower.advance(0.10);
        flower.advance(0.10);
        flower.setUp(false);
        flower.advance(0.10);
        flower.advance(0.10);
        flower.advance(0.10);
        flower.setUp(true);
        flower.advance(0.10);
        assertEquals(Arrays.asList(0.0, 0.125, 0.25, 0.125, 0.0, 0.125), positions);
    }
}
