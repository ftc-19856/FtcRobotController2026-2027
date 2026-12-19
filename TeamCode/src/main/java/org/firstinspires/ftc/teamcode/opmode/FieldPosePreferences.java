package org.firstinspires.ftc.teamcode.opmode;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.ftccommon.external.OnCreate;

/** Persist one complete pose per alliance across Robot Controller and Hub restarts. */
public final class FieldPosePreferences implements FieldPoseMemory.Store {
    private final SharedPreferences prefs;

    @OnCreate
    public static void register(Context context) {
        FieldPoseMemory.store = new FieldPosePreferences(context);
    }

    private FieldPosePreferences(Context context) {
        prefs = context.getSharedPreferences("pedro-field-pose", Context.MODE_PRIVATE);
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
