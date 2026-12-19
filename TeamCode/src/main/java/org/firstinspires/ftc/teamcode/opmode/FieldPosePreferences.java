package org.firstinspires.ftc.teamcode.opmode;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.ftccommon.external.OnCreate;

/** Persist the two alliance poses and the robot's shared flower arm target across restarts. */
public final class FieldPosePreferences implements FieldPoseMemory.Store, FlowerIntake.Store {
    private final SharedPreferences prefs;

    @OnCreate
    public static void register(Context context) {
        FieldPosePreferences preferences = new FieldPosePreferences(context);
        FieldPoseMemory.store = preferences;
        FlowerIntake.store = preferences;
    }

    private FieldPosePreferences(Context context) {
        prefs = context.getSharedPreferences("pedro-field-pose", Context.MODE_PRIVATE);
    }

    @Override public boolean flowerUp() {
        return prefs.getBoolean("flower.up", true);
    }

    @Override public void saveFlowerUp(boolean up) {
        prefs.edit().putBoolean("flower.up", up).apply();
    }

    @Override public Pose load(boolean blue) {
        String key = blue ? "blue" : "red";
        double x = prefs.getFloat(key + ".x", Float.NaN);
        double y = prefs.getFloat(key + ".y", Float.NaN);
        double heading = prefs.getFloat(key + ".heading", Float.NaN);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) return null;
        return new Pose(x, y, heading);
    }

    @Override public void save(boolean blue, Pose pose) {
        String key = blue ? "blue" : "red";
        prefs.edit().putFloat(key + ".x", (float) pose.x())
                .putFloat(key + ".y", (float) pose.y())
                .putFloat(key + ".heading", (float) pose.heading()).apply();
    }
}
