package org.firstinspires.ftc.teamcode.vision;

import android.util.Log;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.io.IOException;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Finds and saves the exposure and gain that read tags or POLLEN best, for the Camera Calibration OpMode. */
public final class LimelightCalibrator implements AutoCloseable {
    private static final String TAG = "CameraCalibrate";
    private static final int FRAMES = 20;
    private static final long FRAMES_TIMEOUT_MS = 600;
    /** The target is still the same POLLEN if it hasn't moved or changed size by more than this. */
    private static final double SAME_DEGREES = 4;
    private static final double SAME_AREA_TIMES = 3;

    private final Limelight3A limelight;
    private final ExecutorService worker = Executors.newSingleThreadExecutor(task -> {
        Thread thread = new Thread(task, TAG);
        thread.setDaemon(true);
        return thread;
    });
    private volatile int pipeline;
    private volatile boolean busy;
    private volatile boolean closed;
    private volatile String message = "";
    private volatile String savedText = "";
    private volatile CameraCalibration found;

    public LimelightCalibrator(Limelight3A limelight) { this.limelight = limelight; }

    public boolean busy() { return busy; }

    public int pipeline() { return pipeline; }

    /** Shows a pipeline with its saved calibration, if it has one. */
    public void select(int next) {
        run("Loading the " + LimelightExposureTuner.name(next) + " pipeline...", () -> {
            pipeline = next;
            found = null;
            limelight.pipelineSwitch(next);
            LimelightApi.waitForPipeline(next);
            CameraCalibration saved = loadSaved(next);
            savedText = saved == null ? "none yet" : saved.settings() + ", brightness " + Math.round(saved.brightness);
            if (saved != null) LimelightApi.send(saved.settings());
            return "Ready. Press A to calibrate.";
        });
    }

    /** For POLLEN, pressing this says that the target on screen is real POLLEN. */
    public void calibrate() {
        boolean pollen = pipeline == RobotConfig.POLLEN_PIPELINE_INDEX;
        run("Calibrating, keep everything still. About half a minute...", () -> {
            found = null;
            LimelightApi.Page page = LimelightApi.page(pipeline);
            CameraCalibration saved = loadSaved(pipeline);
            ExposureSearch.Settings current = saved == null ? page.settings : saved.settings();
            LLResult target = limelight.getLatestResult();
            boolean visible = target != null && target.isValid() && target.getPipelineIndex() == pipeline
                    && target.getStaleness() < 200;
            ExposureSearch.Camera camera = camera(page.area, pollen ? target : null);
            if (pollen && !visible) {
                double level = ExposureSearch.matchBrightness(camera, ExposureSearch.MOVING,
                        CameraTuning.START_BRIGHTNESS, CameraTuning.MAX_HIGHLIGHT);
                camera.apply(ExposureSearch.MOVING.settings(level));
                return "No pollen was seen, so only the brightness was set. If the target is on the pollen now, press A again.";
            }
            ExposureSearch.Found best = pollen
                    ? ExposureSearch.calibrate(camera, current, CameraTuning.START_BRIGHTNESS,
                            CameraTuning.MAX_HIGHLIGHT, ExposureSearch.MOVING)
                    : ExposureSearch.calibrate(camera, current, CameraTuning.START_BRIGHTNESS,
                            CameraTuning.MAX_HIGHLIGHT, ExposureSearch.STEADY, ExposureSearch.MOVING);
            if (best == null) {
                return "NOTHING READ at any setting. Check that the " + (pollen ? "pollen is" : "tags are")
                        + " in view, then press A again.";
            }
            double reading = camera.reading();
            found = new CameraCalibration(Math.round(best.settings.exposure),
                    Math.round(best.settings.gain * 10) / 10.0, LimelightApi.pictureBrightness(page.area)[0]);
            return pollen
                    ? String.format(Locale.US, "FOUND: pollen in %.0f%% of frames. Is the target still the POLLEN? "
                            + "Then press X to save.", reading * 100)
                    : String.format(Locale.US, "FOUND: %.1f tags per frame. Press X to save.", reading);
        });
    }

    public void save() {
        CameraCalibration calibration = found;
        if (calibration == null) {
            if (!busy) message = "Nothing to save yet. Press A to calibrate first.";
            return;
        }
        run("Saving...", () -> {
            CameraCalibration.save(CameraCalibration.file(), pipeline, calibration);
            CameraCalibration saved = CameraCalibration.load(CameraCalibration.file(), pipeline);
            if (saved == null) throw new IOException("the file was empty");
            savedText = saved.settings() + ", brightness " + Math.round(saved.brightness);
            return "SAVED to " + CameraCalibration.file();
        });
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Calibrating", pipeline == RobotConfig.POLLEN_PIPELINE_INDEX
                ? "POLLEN (pipeline 0)" : "TAGS (pipeline " + pipeline + ")");
        telemetry.addData("Status", message);
        CameraCalibration calibration = found;
        if (calibration != null) {
            telemetry.addData("Found", "%s, brightness %.0f", calibration.settings(), calibration.brightness);
            telemetry.addData("Backup code", calibration.code());
        }
        telemetry.addData("Saved on robot", savedText);
    }

    /** Leaves the camera on the POLLEN pipeline with its web page settings, as other OpModes expect. */
    @Override public void close() {
        closed = true;
        worker.execute(() -> {
            try {
                limelight.pipelineSwitch(RobotConfig.POLLEN_PIPELINE_INDEX);
                LimelightApi.send(LimelightApi.page(RobotConfig.POLLEN_PIPELINE_INDEX).settings);
            } catch (IOException e) {
                Log.w(TAG, "Could not put the page settings back: " + e);
            }
        });
        worker.shutdown();
    }

    /** A damaged file counts as no calibration, so it can be replaced. */
    private static CameraCalibration loadSaved(int pipeline) {
        try {
            return CameraCalibration.load(CameraCalibration.file(), pipeline);
        } catch (IOException e) {
            Log.w(TAG, "Ignoring the saved calibration: " + e);
            return null;
        }
    }

    private interface Step { String run() throws IOException, InterruptedException; }

    private void run(String doing, Step step) {
        if (busy || closed) return;
        busy = true;
        message = doing;
        worker.execute(() -> {
            try {
                message = step.run();
            } catch (InterruptedException e) {
                message = "Stopped";
            } catch (IOException | RuntimeException e) {
                message = "FAILED: " + e.getMessage();
            }
            Log.i(TAG, "Pipeline " + pipeline + ": " + message + (found == null ? "" : " " + found.code()));
            busy = false;
        });
    }

    private ExposureSearch.Camera camera(double[] area, LLResult pollen) {
        return new ExposureSearch.Camera() {
            private ExposureSearch.Settings now;

            @Override public void apply(ExposureSearch.Settings next) throws IOException, InterruptedException {
                if (closed) throw new InterruptedException();
                LimelightApi.send(next);
                now = next;
                Thread.sleep(LimelightApi.SETTLE_MS);
            }

            @Override public double[] brightness() throws IOException {
                double[] seen = LimelightApi.pictureBrightness(area);
                Log.i(TAG, now + ": brightness " + seen[0] + " highlight " + seen[1]);
                return seen;
            }

            @Override public double reading() throws InterruptedException {
                double seen = readFrames(pollen);
                Log.i(TAG, now + ": reading " + seen);
                return seen;
            }
        };
    }

    /** Tags per frame, or with a POLLEN target, the share of frames that show that same target. */
    private double readFrames(LLResult pollen) throws InterruptedException {
        double lastFrame = Double.NaN, total = 0;
        int frames = 0;
        long end = System.nanoTime() + FRAMES_TIMEOUT_MS * 1_000_000;
        while (frames < FRAMES && System.nanoTime() < end) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.getPipelineIndex() == pipeline && result.getStaleness() < 100
                    && result.getTimestamp() != lastFrame) {
                lastFrame = result.getTimestamp();
                frames++;
                if (pollen == null) {
                    if (result.getFiducialResults() != null) total += result.getFiducialResults().size();
                } else if (result.isValid() && sameTarget(pollen, result)) {
                    total++;
                }
            }
            Thread.sleep(5);
        }
        return frames == 0 ? 0 : total / frames;
    }

    private static boolean sameTarget(LLResult a, LLResult b) {
        double times = b.getTa() / a.getTa();
        return Math.hypot(a.getTx() - b.getTx(), a.getTy() - b.getTy()) <= SAME_DEGREES
                && times <= SAME_AREA_TIMES && times >= 1 / SAME_AREA_TIMES;
    }
}
