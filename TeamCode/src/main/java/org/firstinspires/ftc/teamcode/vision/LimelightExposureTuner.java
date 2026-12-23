package org.firstinspires.ftc.teamcode.vision;

import android.util.Log;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.io.IOException;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Gives an auto the exposure and gain saved by Camera Calibration. If this auto's INIT view was
 * remembered in normal light, INIT makes a small change when the light is a little different.
 * Otherwise, or if that fails or START comes first, the saved values are used exactly. Without a calibration the Limelight page's own settings are left alone.
 *
 * <p>Works on its own thread, so the OpMode never waits.
 */
public final class LimelightExposureTuner implements AutoCloseable {
    private static final String TAG = "CameraTune";

    private final Limelight3A limelight;
    private final ExecutorService worker = Executors.newSingleThreadExecutor(task -> {
        Thread thread = new Thread(task, TAG);
        thread.setDaemon(true);
        return thread;
    });
    private final Map<Integer, CameraCalibration> calibrated = new ConcurrentHashMap<>();
    private final Map<Integer, ExposureSearch.Settings> adjusted = new ConcurrentHashMap<>();
    private final Map<Integer, ExposureSearch.Settings> page = new ConcurrentHashMap<>();
    private final Map<Integer, String> status = new ConcurrentHashMap<>();
    private volatile boolean busy;
    private volatile boolean cancelled;
    private volatile boolean closed;

    public LimelightExposureTuner(Limelight3A limelight) { this.limelight = limelight; }

    /**
     * Sets up each pipeline in turn, then leaves the camera on finalPipeline. Only for INIT. The
     * view names the auto. With remember, saves how bright it looks now as its normal light.
     */
    public synchronized void tune(String view, boolean remember, int finalPipeline, int... pipelines) {
        if (busy || closed) return;
        busy = true;
        cancelled = false;
        for (int pipeline : pipelines) load(pipeline);
        worker.execute(() -> {
            try {
                for (int pipeline : pipelines) adjust(pipeline, view, remember);
            } finally {
                select(finalPipeline);
                busy = false;
            }
        });
    }

    /** For a START before tune() was called: loads the saved values and uses them exactly. */
    public void useSaved(int finalPipeline, int... pipelines) {
        for (int pipeline : pipelines) {
            load(pipeline);
            CameraCalibration calibration = calibrated.get(pipeline);
            if (calibration != null) {
                status.put(pipeline, "READY, saved " + calibration.settings() + " (START came first)");
            }
        }
        apply(finalPipeline);
    }

    /** Call at START: stop adjusting. A pipeline that hasn't finished uses its saved values exactly. */
    public void finish() { cancelled = true; }

    /** Call after switching pipelines: that makes the Limelight reload its web page settings. */
    public synchronized void apply(int pipeline) {
        ExposureSearch.Settings settings = best(pipeline);
        if (settings == null || closed) return;
        worker.execute(() -> {
            try {
                LimelightApi.waitForPipeline(pipeline);
                notePage(pipeline);
                if (!closed) LimelightApi.send(settings);
            } catch (IOException e) {
                Log.w(TAG, "Pipeline " + pipeline + " kept its page settings: " + e);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
    }

    public void addTelemetry(Telemetry telemetry) {
        for (Map.Entry<Integer, String> entry : status.entrySet()) {
            telemetry.addData("Camera " + name(entry.getKey()), entry.getValue());
        }
    }

    /** Puts the web page settings back on whichever pipeline is loaded. */
    @Override public synchronized void close() {
        if (closed) return;
        cancelled = true;
        closed = true;
        worker.execute(() -> {
            if (page.isEmpty()) return;
            try {
                LimelightApi.waitForSwitch(); // The auto may have just switched pipelines.
                ExposureSearch.Settings settings = page.get(LimelightApi.currentPipeline());
                if (settings != null) LimelightApi.send(settings);
            } catch (IOException e) {
                Log.w(TAG, "Could not put the page settings back: " + e);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
        worker.shutdown();
    }

    static String name(int pipeline) {
        return pipeline == RobotConfig.POLLEN_PIPELINE_INDEX ? "pollen" : "tags";
    }

    private void load(int pipeline) {
        String source = "saved";
        CameraCalibration calibration = null;
        try {
            calibration = CameraCalibration.load(CameraCalibration.file(), pipeline);
        } catch (IOException | RuntimeException e) {
            Log.w(TAG, "Could not load the camera calibration: " + e);
        }
        if (calibration == null) {
            calibration = CameraCalibration.backup(pipeline);
            source = "backup";
        }
        adjusted.remove(pipeline);
        if (calibration == null) {
            calibrated.remove(pipeline);
            status.put(pipeline, "NOT CALIBRATED: using the Limelight page's settings. Run Camera Calibration.");
        } else {
            calibrated.put(pipeline, calibration);
            status.put(pipeline, source + " " + calibration.settings() + ", checking the light, wait...");
        }
    }

    private ExposureSearch.Settings best(int pipeline) {
        ExposureSearch.Settings settings = adjusted.get(pipeline);
        CameraCalibration calibration = calibrated.get(pipeline);
        return settings != null ? settings : calibration == null ? null : calibration.settings();
    }

    /** Records the page settings before changing them, so close() can put them back. */
    private void notePage(int pipeline) {
        if (page.containsKey(pipeline)) return;
        try {
            page.put(pipeline, LimelightApi.page(pipeline).settings);
        } catch (IOException e) {
            Log.w(TAG, "Could not read the page settings: " + e);
        }
    }

    private void adjust(int pipeline, String view, boolean remember) {
        CameraCalibration calibration = calibrated.get(pipeline);
        if (calibration == null) return;
        String exactly = "READY, saved " + calibration.settings();
        try {
            if (cancelled) throw new InterruptedException();
            LimelightApi.Page saved = LimelightApi.page(pipeline);
            page.put(pipeline, saved.settings);
            double normal = remember ? Double.NaN
                    : CameraCalibration.loadView(CameraCalibration.file(), view, pipeline);
            if (!remember && (!CameraTuning.ADJUST_IN_INIT || Double.isNaN(normal))) {
                status.put(pipeline, exactly + (CameraTuning.ADJUST_IN_INIT
                        ? " (to allow small changes, press Y in normal light)" : " (adjusting is off)"));
                return;
            }
            limelight.pipelineSwitch(pipeline);
            LimelightApi.waitForPipeline(pipeline);
            ExposureSearch.Camera camera = new ExposureSearch.Camera() {
                @Override public void apply(ExposureSearch.Settings next) throws IOException, InterruptedException {
                    if (cancelled) throw new InterruptedException();
                    LimelightApi.send(next);
                    Thread.sleep(LimelightApi.SETTLE_MS);
                }

                @Override public double[] brightness() throws IOException {
                    return LimelightApi.pictureBrightness(saved.area);
                }

                @Override public double reading() { return 0; }
            };
            if (remember) {
                camera.apply(calibration.settings());
                double now = camera.brightness()[0];
                if (cancelled) throw new InterruptedException();
                CameraCalibration.saveView(CameraCalibration.file(), view, pipeline, now);
                status.put(pipeline, exactly + String.format(Locale.US,
                        ". REMEMBERED brightness %.0f as this auto's normal light", now));
                return;
            }
            ExposureSearch.Settings settings =
                    ExposureSearch.nudge(camera, calibration.settings(), normal, CameraTuning.MAX_ADJUSTMENT);
            double brightness = LimelightApi.pictureBrightness(saved.area)[0];
            if (cancelled) throw new InterruptedException();
            adjusted.put(pipeline, settings);
            boolean different = Math.abs(brightness - normal) > 0.25 * normal;
            status.put(pipeline, String.format(Locale.US, "READY, %s (saved %s), brightness %.0f of %.0f%s", settings,
                    calibration.settings(), brightness, normal,
                    different ? ". VERY DIFFERENT from normal" : ""));
        } catch (InterruptedException e) {
            status.put(pipeline, exactly + " (START came first)");
        } catch (IOException | RuntimeException e) {
            status.put(pipeline, exactly + " (could not check the light: " + e.getMessage() + ")");
        }
        Log.i(TAG, "Pipeline " + pipeline + ": " + status.get(pipeline));
    }

    private void select(int pipeline) {
        if (closed) return; // The OpMode has ended; the camera may belong to the next one.
        try {
            limelight.pipelineSwitch(pipeline);
            LimelightApi.waitForPipeline(pipeline);
            ExposureSearch.Settings settings = best(pipeline);
            if (settings == null) return;
            notePage(pipeline);
            if (!closed) LimelightApi.send(settings);
        } catch (IOException e) {
            Log.w(TAG, "Could not finish on pipeline " + pipeline + ": " + e);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
