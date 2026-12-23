package org.firstinspires.ftc.teamcode.vision;

import android.util.Log;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Finds and saves the exposure and gain that read tags or POLLEN best, for the Camera Calibration OpMode. */
public final class LimelightCalibrator implements AutoCloseable {
    private static final String TAG = "CameraCalibrate";
    private static final int FRAMES = 20;
    private static final long FRAMES_TIMEOUT_MS = 600;
    private static final double MIN_POLLEN_RATE = 0.80;

    private final Limelight3A limelight;
    private final double minPollenArea;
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

    public LimelightCalibrator(Limelight3A limelight, double minPollenArea) {
        this.limelight = limelight;
        this.minPollenArea = minPollenArea;
    }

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
            LLResult reference = pollen ? findPollen() : null;
            if (pollen && reference == null) {
                message = "Looking for pollen at a better brightness. Keep the ball still.";
                ExposureSearch.Camera preview = camera(page.area, null);
                double level = ExposureSearch.matchBrightness(preview, ExposureSearch.MOVING,
                        CameraTuning.START_BRIGHTNESS, CameraTuning.MAX_HIGHLIGHT);
                preview.apply(ExposureSearch.MOVING.settings(level));
                reference = findPollen();
                if (reference == null) return "No pollen found. Check the ball in the preview and press A again.";
            }
            ExposureSearch.Camera camera = camera(page.area, reference);
            ExposureSearch.Found best = ExposureSearch.calibrate(camera, current,
                    CameraTuning.START_BRIGHTNESS, CameraTuning.MAX_HIGHLIGHT,
                    pollen ? ExposureSearch.Target.POLLEN : ExposureSearch.Target.TAGS);
            if (best == null) {
                return "NOTHING READ at any setting. Check that the " + (pollen ? "pollen is" : "tags are")
                        + " in view, then press A again.";
            }
            double reading = camera.reading();
            if (pollen && Math.min(best.reading, reading) < MIN_POLLEN_RATE) {
                camera.apply(current);
                return String.format(Locale.US, "Unsteady pollen (%.0f%% sweep, %.0f%% recheck). "
                        + "Need %.0f%% in both. Check the box and press A again.",
                        best.reading * 100, reading * 100, MIN_POLLEN_RATE * 100);
            }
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
                double seen = scoreFrames(pollen);
                if (pollen != null) {
                    message = String.format(Locale.US, "Testing %s | pollen in %.0f%% of frames", now, seen * 100);
                }
                Log.i(TAG, now + ": reading " + seen);
                return seen;
            }
        };
    }

    private List<LLResult> readFrames() throws InterruptedException {
        List<LLResult> frames = new ArrayList<>(FRAMES);
        double lastFrame = Double.NaN;
        long end = System.nanoTime() + FRAMES_TIMEOUT_MS * 1_000_000;
        while (frames.size() < FRAMES && System.nanoTime() < end) {
            if (closed) throw new InterruptedException();
            LLResult result = limelight.getLatestResult();
            if (result != null && result.getPipelineIndex() == pipeline && result.getStaleness() < 100
                    && Double.isFinite(result.getTimestamp()) && result.getTimestamp() != lastFrame) {
                lastFrame = result.getTimestamp();
                frames.add(result);
            }
            Thread.sleep(5);
        }
        return frames;
    }

    /** A small, flickering ball can be absent in the exact frame when A is pressed. */
    private LLResult findPollen() throws InterruptedException {
        LLResult best = null;
        for (LLResult frame : readFrames()) {
            if (usablePollen(frame) && (best == null || frame.getTa() > best.getTa())) best = frame;
        }
        return best;
    }

    private boolean usablePollen(LLResult frame) {
        return frame.isValid() && Double.isFinite(frame.getTx()) && Double.isFinite(frame.getTy())
                && Double.isFinite(frame.getTa()) && frame.getTa() > 0 && frame.getTa() >= minPollenArea;
    }

    /** Tags per frame, or the fraction of frames showing the same stationary ball. */
    private double scoreFrames(LLResult pollen) throws InterruptedException {
        List<LLResult> frames = readFrames();
        if (frames.isEmpty()) return 0;
        double total = 0;
        for (LLResult frame : frames) {
            if (pollen == null) {
                if (frame.getFiducialResults() != null) total += frame.getFiducialResults().size();
            } else if (usablePollen(frame)) {
                double offset = Math.hypot(pollen.getTx() - frame.getTx(), pollen.getTy() - frame.getTy());
                if (samePollen(offset, frame.getTa() / pollen.getTa())) total++;
            }
        }
        // Slower pipelines may yield fewer than 20 frames. Reject a stalled pollen feed.
        if (pollen != null && frames.size() < FRAMES / 2) return 0;
        return total / frames.size();
    }

    static boolean samePollen(double offsetDegrees, double areaRatio) {
        // A dim image may show only a fragment. A much larger box is credible when its
        // center stays tightly aligned, but a shrinking fragment should not win the sweep.
        return offsetDegrees <= 4 && areaRatio >= 1.0 / 3
                && (areaRatio <= 3 || offsetDegrees <= 1.5);
    }
}
