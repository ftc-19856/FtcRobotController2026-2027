package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class TransferColorTest {
    private final NormalizedRGBA colors = new NormalizedRGBA();
    private int colorReads, distanceReads;
    // Anything besides reading fails the test.
    private final TransferColor color = new TransferColor((NormalizedColorSensor) Proxy.newProxyInstance(
            NormalizedColorSensor.class.getClassLoader(),
            new Class<?>[] {NormalizedColorSensor.class, DistanceSensor.class}, (proxy, method, args) -> {
                switch (method.getName()) {
                    case "getNormalizedColors": colorReads++; return colors;
                    case "getDistance": distanceReads++; return 2.34;
                    default: throw new AssertionError(method);
                }
            }));

    private void see(int red, int green, int blue) {
        colors.red = red / 65535f;
        colors.green = green / 65535f;
        colors.blue = blue / 65535f;
    }

    @Test public void showsYellowAndTheReadings() {
        assertEquals("no reading", color.describe());
        assertFalse(color.yellow());
        see(200, 180, 40);
        color.update(0, false);
        color.update(0.06, false);
        assertTrue(color.yellow());
        assertEquals("YELLOW rgb 200/180/40 hue 53 distance 2.3cm", color.describe());
        see(200, 30, 40);
        color.update(0.12, false);
        assertFalse(color.yellow());
    }

    @Test public void colorAndDistanceTakeTurnsAtALimitedRate() {
        for (int i = 0; i < 200; i++) color.update(i * 0.01, false);
        assertTrue("color " + colorReads, colorReads >= 16 && colorReads <= 20);
        assertTrue("distance " + distanceReads, distanceReads >= 16 && distanceReads <= 20);
    }

    @Test public void hueGoesAroundTheColorWheel() {
        assertEquals(0, TransferColor.hue(100, 0, 0), 1e-9);
        assertEquals(60, TransferColor.hue(100, 100, 0), 1e-9);
        assertEquals(120, TransferColor.hue(0, 100, 0), 1e-9);
        assertEquals(240, TransferColor.hue(0, 0, 100), 1e-9);
        assertEquals(300, TransferColor.hue(100, 0, 100), 1e-9);
        assertEquals(0, TransferColor.hue(50, 50, 50), 1e-9);
    }

    @Test public void aMissingSensorIsIgnored() {
        TransferColor missing = new TransferColor((NormalizedColorSensor) null);
        missing.update(0, true);
        assertFalse(missing.yellow());
    }
}
