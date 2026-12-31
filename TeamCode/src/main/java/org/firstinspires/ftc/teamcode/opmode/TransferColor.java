package org.firstinspires.ftc.teamcode.opmode;

import android.util.Log;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.Locale;

/** Shows and logs what the transfer color sensor sees. It never controls anything. */
final class TransferColor {
    private static final String TAG = "TransferColor";
    /** Color and distance take turns, each 10 times a second, since every reading delays the loop. */
    private static final double SAMPLE_SECONDS = 0.05;
    /** REV Color Sensor V3 full scale, to show the same numbers as the autos. */
    private static final double FULL_SCALE = 65535;

    private final NormalizedColorSensor sensor;
    private double lastSample = Double.NEGATIVE_INFINITY;
    private boolean distanceNext;
    private boolean seen;
    private int red, green, blue;
    private double centimeters = Double.NaN;

    TransferColor(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(NormalizedColorSensor.class, RobotConfig.TRANSFER_COLOR_SENSOR));
    }

    TransferColor(NormalizedColorSensor sensor) { this.sensor = sensor; }

    /** Reads the sensor when due. With logging, writes every color reading to logcat. */
    void update(double now, boolean logging) {
        if (sensor == null || now - lastSample < SAMPLE_SECONDS) return;
        lastSample = now;
        if (distanceNext && sensor instanceof DistanceSensor) {
            centimeters = ((DistanceSensor) sensor).getDistance(DistanceUnit.CM);
        } else {
            NormalizedRGBA colors = sensor.getNormalizedColors();
            red = (int) Math.round(colors.red * FULL_SCALE);
            green = (int) Math.round(colors.green * FULL_SCALE);
            blue = (int) Math.round(colors.blue * FULL_SCALE);
            seen = true;
            if (logging) Log.i(TAG, describe());
        }
        distanceNext = !distanceNext;
    }

    /** The same yellow test the autos use to count POLLEN. */
    boolean yellow() { return seen && PedroPollenShootAndPark.isYellow(red, green, blue); }

    void addTelemetry(Telemetry telemetry) {
        if (sensor == null) {
            telemetry.addData("Transfer color", "Sensor not found: " + RobotConfig.TRANSFER_COLOR_SENSOR);
        } else {
            telemetry.addData("Transfer color", describe());
        }
    }

    /** One line for telemetry and logcat. */
    String describe() {
        if (!seen) return "no reading";
        return String.format(Locale.US, "%s rgb %d/%d/%d hue %.0f distance %s", yellow() ? "YELLOW" : "not yellow",
                red, green, blue, hue(red, green, blue),
                Double.isFinite(centimeters) ? String.format(Locale.US, "%.1fcm", centimeters) : "-");
    }

    /** Degrees around the color wheel: red 0, yellow 60, green 120, blue 240. */
    static double hue(double red, double green, double blue) {
        double max = Math.max(red, Math.max(green, blue)), range = max - Math.min(red, Math.min(green, blue));
        if (range <= 0) return 0;
        double sixth = max == red ? (green - blue) / range
                : max == green ? 2 + (blue - red) / range : 4 + (red - green) / range;
        return (60 * sixth + 360) % 360;
    }
}
