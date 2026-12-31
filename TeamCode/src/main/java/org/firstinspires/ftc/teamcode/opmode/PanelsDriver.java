package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.gamepad.PanelsGamepad;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Adds the Panels First Gamepad widget to Driver 1's gamepad, so either one can drive. Panels drops
 * an input that hasn't been refreshed for about 60 ms, so the robot stops if the page goes away.
 */
final class PanelsDriver {
    /**
     * A held button stays down through gaps this long. Otherwise a short Wi-Fi delay would count
     * as a second press and switch a toggle back. The sticks get no such grace: they just stop.
     */
    static final double BUTTON_GRACE_SECONDS = 0.20;
    private static final int BUTTONS = 14;

    private final double[] lastPressed = new double[BUTTONS];
    private boolean active;

    PanelsDriver() { java.util.Arrays.fill(lastPressed, Double.NEGATIVE_INFINITY); }

    /** Call once at the start of each loop. The SDK rewrites the gamepad before the next one. */
    void addTo(Gamepad driver) {
        // Not the OpMode's runtime, which starts again from zero at START.
        add(driver, PanelsGamepad.INSTANCE.getFirstManager().getAsFTCGamepad(), System.nanoTime() / 1e9);
    }

    void add(Gamepad driver, Gamepad panels, double now) {
        active = panels.left_stick_x != 0 || panels.left_stick_y != 0
                || panels.right_stick_x != 0 || panels.right_stick_y != 0;
        driver.left_stick_x = larger(driver.left_stick_x, panels.left_stick_x);
        driver.left_stick_y = larger(driver.left_stick_y, panels.left_stick_y);
        driver.right_stick_x = larger(driver.right_stick_x, panels.right_stick_x);
        driver.right_stick_y = larger(driver.right_stick_y, panels.right_stick_y);
        if (held(0, panels.left_trigger > 0.5, now)) driver.left_trigger = 1;
        if (held(1, panels.right_trigger > 0.5, now)) driver.right_trigger = 1;
        driver.a |= held(2, panels.a, now);
        driver.b |= held(3, panels.b, now);
        driver.x |= held(4, panels.x, now);
        driver.y |= held(5, panels.y, now);
        driver.dpad_up |= held(6, panels.dpad_up, now);
        driver.dpad_down |= held(7, panels.dpad_down, now);
        driver.dpad_left |= held(8, panels.dpad_left, now);
        driver.dpad_right |= held(9, panels.dpad_right, now);
        driver.left_bumper |= held(10, panels.left_bumper, now);
        driver.right_bumper |= held(11, panels.right_bumper, now);
        driver.left_stick_button |= held(12, panels.left_stick_button, now);
        driver.right_stick_button |= held(13, panels.right_stick_button, now);
    }

    /** Whether Panels moved a stick or held a button in the last loop. */
    boolean active() { return active; }

    private boolean held(int button, boolean pressed, double now) {
        if (pressed) lastPressed[button] = now;
        boolean held = now - lastPressed[button] <= BUTTON_GRACE_SECONDS;
        active |= held;
        return held;
    }

    /** Whichever stick is pushed further, so a drifting one can't take over from the other. */
    private static float larger(float a, float b) { return Math.abs(b) > Math.abs(a) ? b : a; }
}
