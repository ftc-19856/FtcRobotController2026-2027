package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.util.Toggle;
import org.junit.Test;

public class PanelsDriverTest {
    private final PanelsDriver driver = new PanelsDriver();

    @Test public void withoutPanelsTheDriverStationGamepadIsUnchanged() {
        Gamepad pad = new Gamepad();
        pad.left_stick_y = -0.7f;
        pad.left_trigger = 0.3f;
        pad.a = true;
        pad.start = true;
        driver.add(pad, new Gamepad(), 0);
        assertEquals(-0.7f, pad.left_stick_y, 0);
        assertEquals(0.3f, pad.left_trigger, 0);
        assertTrue(pad.a && pad.start);
        assertFalse(pad.b || pad.x || pad.y || pad.left_bumper || pad.dpad_up);
        assertFalse(driver.active());
    }

    @Test public void everyPanelsControlTheTeleOpUsesGetsThrough() {
        Gamepad panels = new Gamepad();
        panels.left_stick_x = 0.1f;
        panels.left_stick_y = -0.2f;
        panels.right_stick_x = 0.3f;
        panels.left_trigger = 1;
        panels.a = panels.b = panels.x = panels.y = true;
        panels.dpad_up = panels.dpad_down = panels.dpad_left = panels.dpad_right = true;
        panels.left_bumper = panels.right_bumper = panels.left_stick_button = true;
        Gamepad pad = new Gamepad();
        driver.add(pad, panels, 0);
        assertEquals(0.1f, pad.left_stick_x, 0);
        assertEquals(-0.2f, pad.left_stick_y, 0);
        assertEquals(0.3f, pad.right_stick_x, 0);
        assertEquals(1, pad.left_trigger, 0);
        assertTrue(pad.a && pad.b && pad.x && pad.y);
        assertTrue(pad.dpad_up && pad.dpad_down && pad.dpad_left && pad.dpad_right);
        assertTrue(pad.left_bumper && pad.right_bumper && pad.left_stick_button);
        assertTrue(driver.active());
    }

    @Test public void theStickPushedFurtherWins() {
        Gamepad pad = new Gamepad(), panels = new Gamepad();
        pad.left_stick_y = -1;
        panels.left_stick_y = 0.02f;
        pad.right_stick_x = 0.02f;
        panels.right_stick_x = -0.8f;
        driver.add(pad, panels, 0);
        assertEquals(-1, pad.left_stick_y, 0);
        assertEquals(-0.8f, pad.right_stick_x, 0);
    }

    @Test public void aHeldButtonWithADelayTogglesOnlyOnce() {
        Toggle intake = new Toggle(false, false);
        for (int loop = 0; loop < 100; loop++) {
            double now = loop * 0.02;
            Gamepad panels = new Gamepad(), pad = new Gamepad();
            boolean gap = loop >= 20 && loop < 27; // Panels drops the press for 140 ms.
            panels.x = loop >= 5 && loop < 50 && !gap;
            driver.add(pad, panels, now);
            intake.update(pad.x);
            if (loop >= 5 && loop < 50) assertTrue("loop " + loop, pad.x);
        }
        assertTrue(intake.get());
        Gamepad pad = new Gamepad();
        driver.add(pad, new Gamepad(), 2);
        assertFalse(pad.x);
    }

    @Test public void theSticksStopAtOnceWhenPanelsStopsSending() {
        Gamepad panels = new Gamepad();
        panels.left_stick_y = -1;
        driver.add(new Gamepad(), panels, 0);
        Gamepad pad = new Gamepad();
        driver.add(pad, new Gamepad(), 0.02);
        assertEquals(0, pad.left_stick_y, 0);
    }
}
