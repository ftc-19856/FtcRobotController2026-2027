package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.Servo;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class FlowerIntakeTest {
    private static Servo recordPositions(List<Double> commands) {
        return (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[] {Servo.class}, (proxy, method, args) -> {
                    if (!method.getName().equals("setPosition")) throw new AssertionError(method);
                    commands.add((double) args[0]);
                    return null;
                });
    }

    @Test public void firstMoveUsesMidpointAndHonorsEarlyTriggerChange() throws InterruptedException {
        List<Double> normal = new ArrayList<>();
        List<Double> changed = new ArrayList<>();
        FlowerIntake auto = new FlowerIntake(recordPositions(normal));
        FlowerIntake tele = new FlowerIntake(recordPositions(changed));
        tele.setUp(false);
        assertEquals(Arrays.asList(0.5), normal);
        assertEquals(Arrays.asList(0.5), changed);

        Thread.sleep((long) (FlowerIntake.MIDPOINT_SECONDS * 1000) + 20);
        auto.update();
        tele.update();
        auto.update();
        tele.update();
        assertEquals(Arrays.asList(0.5, 1.0), normal);
        assertEquals(Arrays.asList(0.5, 0.0), changed);

        auto.setUp(false);
        auto.setUp(true);
        assertEquals(Arrays.asList(0.5, 1.0, 0.0, 1.0), normal);
    }
}
