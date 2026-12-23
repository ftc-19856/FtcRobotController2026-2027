package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RobotConfig;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.Locale;
import java.util.Properties;

/**
 * The exposure and gain that Camera Calibration found for a pipeline, and the picture brightness
 * they gave. Kept in FIRST/settings on the robot, so it outlasts restarts and new installs.
 */
final class CameraCalibration {
    /** Used if the robot has no saved file. Copy the line Camera Calibration shows after saving. */
    static final CameraCalibration TAGS_BACKUP = null;
    static final CameraCalibration POLLEN_BACKUP = null;

    private static final String FILE = "limelight-exposure.properties";

    final double exposure, gain, brightness;

    CameraCalibration(double exposure, double gain, double brightness) {
        if (!(exposure >= 2 && exposure <= ExposureSearch.MAX_EXPOSURE)
                || !(gain >= 1 && gain <= ExposureSearch.MAX_GAIN)
                || !(brightness >= 0 && brightness <= 255)) {
            throw new IllegalArgumentException("camera calibration out of range");
        }
        this.exposure = exposure;
        this.gain = gain;
        this.brightness = brightness;
    }

    ExposureSearch.Settings settings() { return new ExposureSearch.Settings(exposure, gain); }

    /** Ready to paste over the null backup above. */
    String code() {
        return String.format(Locale.US, "new CameraCalibration(%.0f, %.1f, %.0f)", exposure, gain, brightness);
    }

    static File file() { return AppUtil.getInstance().getSettingsFile(FILE); }

    static CameraCalibration backup(int pipeline) {
        return pipeline == RobotConfig.POLLEN_PIPELINE_INDEX ? POLLEN_BACKUP : TAGS_BACKUP;
    }

    /** The saved calibration, or null if there is none. */
    static CameraCalibration load(File file, int pipeline) throws IOException {
        Properties saved = read(file);
        String prefix = "pipeline" + pipeline + ".";
        if (saved.getProperty(prefix + "exposure") == null) return null;
        try {
            return new CameraCalibration(number(saved, prefix + "exposure"), number(saved, prefix + "lcgain"),
                    number(saved, prefix + "brightness"));
        } catch (IllegalArgumentException e) {
            throw new IOException("the saved camera calibration is damaged", e);
        }
    }

    /**
     * Brightness an auto's INIT view had in normal light with the calibrated settings, or NaN if it
     * was never remembered. Each auto has its own, since its view differs from the calibration spot's.
     */
    static double loadView(File file, String view, int pipeline) throws IOException {
        String value = read(file).getProperty(viewKey(view, pipeline));
        if (value == null) return Double.NaN;
        try {
            double brightness = Double.parseDouble(value.trim());
            if (brightness >= 0 && brightness <= 255) return brightness;
        } catch (NumberFormatException e) {
            // Reported below.
        }
        throw new IOException("the remembered view is damaged");
    }

    static void saveView(File file, String view, int pipeline, double brightness) throws IOException {
        Properties saved = read(file);
        saved.setProperty(viewKey(view, pipeline), String.format(Locale.US, "%.0f", brightness));
        write(file, saved);
    }

    private static String viewKey(String view, int pipeline) { return "view." + view + viewEnd(pipeline); }

    private static String viewEnd(int pipeline) { return ".pipeline" + pipeline; }

    /** Saves one pipeline and keeps the others. Forgets its INIT views, which used the old settings. */
    static void save(File file, int pipeline, CameraCalibration calibration) throws IOException {
        Properties saved;
        try {
            saved = read(file);
        } catch (IOException e) {
            saved = new Properties(); // Damaged, so replace it.
        }
        String prefix = "pipeline" + pipeline + ".";
        saved.setProperty(prefix + "exposure", String.format(Locale.US, "%.0f", calibration.exposure));
        saved.setProperty(prefix + "lcgain", String.format(Locale.US, "%.1f", calibration.gain));
        saved.setProperty(prefix + "brightness", String.format(Locale.US, "%.0f", calibration.brightness));
        for (String key : saved.stringPropertyNames()) {
            if (key.startsWith("view.") && key.endsWith(viewEnd(pipeline))) saved.remove(key);
        }
        write(file, saved);
    }

    /** Writes a new file first, so a power cut can't ruin the old one. */
    private static void write(File file, Properties saved) throws IOException {
        File next = new File(file.getPath() + ".new");
        try (FileOutputStream output = new FileOutputStream(next)) {
            saved.store(output, "Limelight exposure (0.01 ms) and gain from Camera Calibration");
            output.getFD().sync();
        }
        if (!next.renameTo(file) && (!file.delete() || !next.renameTo(file))) {
            throw new IOException("could not write " + file);
        }
    }

    private static Properties read(File file) throws IOException {
        Properties saved = new Properties();
        if (file.exists()) {
            try (InputStream input = new FileInputStream(file)) {
                saved.load(input);
            } catch (IllegalArgumentException e) {
                throw new IOException("the saved camera calibration is damaged", e);
            }
        }
        return saved;
    }

    private static double number(Properties saved, String key) {
        String value = saved.getProperty(key);
        if (value == null) throw new IllegalArgumentException("missing " + key);
        return Double.parseDouble(value.trim());
    }
}
