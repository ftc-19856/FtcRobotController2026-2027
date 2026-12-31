package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

/**
 * Warns the driver when the intake motor works hard for a while, as when two NECTAR jam it. Only
 * watches the motor's current; it never changes the motor's power.
 */
@Configurable
public final class IntakeLoad {
    /** A first guess. Set it between the current with a normal ball and the current when jammed. */
    public static volatile double JAM_AMPS = 5.0;
    /** How long the current must stay high, so grabbing a ball normally doesn't warn. */
    public static volatile double JAM_SECONDS = 0.30;
    private static final double STARTUP_SECONDS = 0.30;
    /** The warning ends once the current stays under this share of the limit for as long. */
    private static final double CLEAR_SHARE = 0.8;
    /** Each reading takes the Hub a moment, so don't slow every loop with one. */
    private static final double SAMPLE_SECONDS = 0.05;

    private final DcMotorEx motor;
    private double onSince = Double.NaN;
    private double lastSample;
    private double changeSince = Double.NaN;
    private double amps = Double.NaN;
    private double peak;
    private boolean jammed;

    IntakeLoad(DcMotor motor) { this.motor = motor instanceof DcMotorEx ? (DcMotorEx) motor : null; }

    /** Returns true once, when the intake starts to jam. */
    boolean update(boolean intakeOn, double now) {
        if (motor == null) return false;
        if (!intakeOn) {
            // The peak stays on screen, so it can still be read after stopping or reversing.
            onSince = Double.NaN;
            changeSince = Double.NaN;
            amps = Double.NaN;
            jammed = false;
            return false;
        }
        if (Double.isNaN(onSince)) {
            onSince = now;
            lastSample = Double.NEGATIVE_INFINITY;
            peak = 0;
        }
        // A motor always draws a lot while it gets up to speed.
        if (now - onSince < STARTUP_SECONDS || now - lastSample < SAMPLE_SECONDS) return false;
        lastSample = now;
        amps = motor.getCurrent(CurrentUnit.AMPS);
        if (!Double.isFinite(amps)) return false;
        peak = Math.max(peak, amps);

        double limit = JAM_AMPS;
        boolean changing = limit > 0 && (jammed ? amps < CLEAR_SHARE * limit : amps >= limit);
        if (!changing) {
            changeSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(changeSince)) changeSince = now;
        if (now - changeSince < JAM_SECONDS) return false;
        changeSince = Double.NaN;
        jammed = !jammed;
        return jammed;
    }

    boolean jammed() { return jammed; }

    void addTelemetry(Telemetry telemetry) {
        if (motor == null) return;
        if (jammed) telemetry.addLine("INTAKE JAMMING: hold LB to spit the balls out");
        telemetry.addData("Intake current now / peak / limit (A)", "%s / %.1f / %.1f",
                Double.isFinite(amps) ? String.format(Locale.US, "%.1f", amps) : "-", peak, JAM_AMPS);
    }

    /** For logcat, to choose the limit after a run. */
    String log() {
        return String.format(Locale.US, "intake %.1fA peak %.1fA%s", amps, peak, jammed ? " JAM" : "");
    }
}
