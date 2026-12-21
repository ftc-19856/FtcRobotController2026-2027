package org.firstinspires.ftc.teamcode.opmode;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.ftccommon.external.OnCreate;

/**
 * Persist the two alliance poses and the robot's shared flower arm target across restarts,
 * in shared_prefs/pedro-field-pose.xml.
 *
 * <p>Don't rely on {@link OnCreate} alone. Sinister (Dairy) takes over the SDK's class scanning
 * and on 12-19 this hook never ran: the file did not exist after a day of runs, and every
 * OpMode in one app session shared the in-memory fallback instead. {@link FieldPoseMemory}
 * and {@link FlowerIntake} therefore install this store from the OpMode's own context too.
 */
public final class FieldPosePreferences implements FieldPoseMemory.Store, FlowerIntake.Store {
    private static FieldPosePreferences installed;

    private final SharedPreferences prefs;

    @OnCreate
    public static void register(Context context) {
        install(context);
    }

    /** Use the persistent store from now on. Safe to call from every OpMode. */
    static synchronized void install(Context context) {
        if (installed != null || context == null) return;
        installed = new FieldPosePreferences(context.getApplicationContext() != null
                ? context.getApplicationContext() : context);
        FieldPoseMemory.store = installed;
        FlowerIntake.store = installed;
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

    @Override public Pose load(boolean blue) { return read(blue ? "blue" : "red"); }

    @Override public void save(boolean blue, Pose pose) { write(blue ? "blue" : "red", pose); }

    @Override public void clear(boolean blue) { write(blue ? "blue" : "red", null); }

    @Override public Pose loadStart(boolean blue) { return read(blue ? "blue.start" : "red.start"); }

    @Override public void saveStart(boolean blue, Pose start) {
        write(blue ? "blue.start" : "red.start", start);
    }

    @Override public boolean lost() { return prefs.getBoolean("lost", false); }

    @Override public void saveLost(boolean lost) { prefs.edit().putBoolean("lost", lost).apply(); }

    private Pose read(String key) {
        double x = prefs.getFloat(key + ".x", Float.NaN);
        double y = prefs.getFloat(key + ".y", Float.NaN);
        double heading = prefs.getFloat(key + ".heading", Float.NaN);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) return null;
        return new Pose(x, y, heading);
    }

    private void write(String key, Pose pose) {
        SharedPreferences.Editor edit = prefs.edit();
        if (pose == null) {
            edit.remove(key + ".x").remove(key + ".y").remove(key + ".heading");
        } else {
            edit.putFloat(key + ".x", (float) pose.x()).putFloat(key + ".y", (float) pose.y())
                    .putFloat(key + ".heading", (float) pose.heading());
        }
        edit.apply();
    }
}
