package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/**
 * The Limelight requests the FTC SDK doesn't offer: changing exposure and gain on their own, and
 * measuring picture brightness. Every call waits for the camera, so use it only from a worker thread.
 *
 * <p>Changes are sent without "flush", so the settings saved in the web page stay as they are and
 * come back when the pipeline is loaded again (checked on the robot 12-22).
 */
final class LimelightApi {
    static final long SETTLE_MS = 200;
    private static final int TIMEOUT_MS = 1000;
    /** The picture took up to about 1 s to settle after a pipeline switch on 12-22. */
    private static final long SWITCH_MS = 700;
    private static final int MAX_JPEG_BYTES = 2 * 1024 * 1024;

    private LimelightApi() { }

    /** What the web page has saved for a pipeline. */
    static final class Page {
        final ExposureSearch.Settings settings;
        final double[] area;

        private Page(ExposureSearch.Settings settings, double[] area) {
            this.settings = settings;
            this.area = area;
        }
    }

    static Page page(int pipeline) throws IOException {
        try {
            JSONObject json = new JSONObject(get("/pipeline-atindex?index=" + pipeline));
            return new Page(new ExposureSearch.Settings(json.getDouble("exposure"), json.getDouble("lcgain")),
                    pictureArea(json));
        } catch (JSONException e) {
            throw new IOException("camera settings could not be read", e);
        }
    }

    static void waitForPipeline(int pipeline) throws IOException, InterruptedException {
        for (int i = 0; i < 20; i++) {
            if (currentPipeline() == pipeline) {
                Thread.sleep(SWITCH_MS);
                return;
            }
            Thread.sleep(25);
        }
        throw new IOException("pipeline " + pipeline + " did not load");
    }

    static void waitForSwitch() throws InterruptedException { Thread.sleep(SWITCH_MS); }

    static int currentPipeline() throws IOException {
        try {
            return new JSONObject(get("/status")).getInt("pipelineIndex");
        } catch (JSONException e) {
            throw new IOException("camera status could not be read", e);
        }
    }

    /**
     * Top and bottom of the part of the picture the pipeline uses, as fractions. The pollen pipeline
     * ignores the top, where windows and lights are. Its crop is sideways to our upright picture.
     */
    private static double[] pictureArea(JSONObject settings) throws JSONException {
        if (settings.getInt("image_flip") != 2) return new double[] {0, 1};
        return new double[] {(settings.getDouble("crop_x_min") + 1) / 2, (settings.getDouble("crop_x_max") + 1) / 2};
    }

    /** Reads frames until two in a row match, in case the picture is still changing. */
    static double[] pictureBrightness(double[] area) throws IOException {
        HttpURLConnection connection = open(":5800/");
        try (InputStream input = new BufferedInputStream(connection.getInputStream())) {
            MjpegFrameReader.readWholeFrame(input, MAX_JPEG_BYTES);
            double[] previous = frameBrightness(input, area);
            for (int i = 0; i < 4; i++) {
                double[] next = frameBrightness(input, area);
                if (Math.abs(next[0] - previous[0]) <= 3) return next;
                previous = next;
            }
            return previous;
        } finally {
            connection.disconnect();
        }
    }

    private static double[] frameBrightness(InputStream input, double[] area) throws IOException {
        byte[] jpeg = MjpegFrameReader.readWholeFrame(input, MAX_JPEG_BYTES);
        BitmapFactory.Options options = new BitmapFactory.Options();
        options.inSampleSize = 8;
        Bitmap bitmap = BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length, options);
        if (bitmap == null) throw new IOException("camera picture could not be read");
        int width = bitmap.getWidth(), height = bitmap.getHeight();
        int[] pixels = new int[width * height];
        bitmap.getPixels(pixels, 0, width, 0, 0, width, height);
        bitmap.recycle();
        int[] counts = new int[256];
        int first = (int) (height * area[0]) * width, end = (int) Math.ceil(height * area[1]) * width;
        for (int i = Math.max(0, first); i < Math.min(pixels.length, end); i++) {
            int p = pixels[i];
            counts[(299 * (p >> 16 & 255) + 587 * (p >> 8 & 255) + 114 * (p & 255)) / 1000]++;
        }
        return ExposureSearch.percentiles(counts);
    }

    static void send(ExposureSearch.Settings settings) throws IOException {
        String json = String.format(java.util.Locale.US, "{\"exposure\":%.0f,\"lcgain\":%.1f}",
                settings.exposure, settings.gain);
        HttpURLConnection connection = open(":5807/update-pipeline");
        try {
            connection.setRequestMethod("POST");
            connection.setDoOutput(true);
            connection.setRequestProperty("Content-Type", "application/json");
            try (OutputStream output = connection.getOutputStream()) {
                output.write(json.getBytes(StandardCharsets.UTF_8));
            }
            if (connection.getResponseCode() != HttpURLConnection.HTTP_OK) {
                throw new IOException("camera refused the settings: " + connection.getResponseCode());
            }
        } finally {
            connection.disconnect();
        }
    }

    private static String get(String path) throws IOException {
        HttpURLConnection connection = open(":5807" + path);
        try (InputStream input = connection.getInputStream()) {
            ByteArrayOutputStream body = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            for (int n; (n = input.read(buffer)) > 0; ) body.write(buffer, 0, n);
            return body.toString("UTF-8");
        } finally {
            connection.disconnect();
        }
    }

    private static HttpURLConnection open(String portAndPath) throws IOException {
        HttpURLConnection connection = (HttpURLConnection)
                new URL("http://" + RobotConfig.LIMELIGHT_IP + portAndPath).openConnection();
        connection.setConnectTimeout(TIMEOUT_MS);
        connection.setReadTimeout(TIMEOUT_MS);
        connection.setUseCaches(false);
        return connection;
    }
}
