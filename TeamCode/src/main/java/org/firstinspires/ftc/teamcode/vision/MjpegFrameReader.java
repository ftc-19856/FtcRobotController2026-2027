package org.firstinspires.ftc.teamcode.vision;

import java.io.ByteArrayOutputStream;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;

/** Reads one bounded JPEG from a multipart camera stream. */
final class MjpegFrameReader {
    private MjpegFrameReader() { }

    /**
     * Reads the next undamaged JPEG using each part's Content-Length. The Limelight drops bytes when
     * a viewer reads slowly (seen 12-22), and a JPEG with bytes missing still decodes, but wrongly.
     */
    static byte[] readWholeFrame(InputStream input, int maxBytes) throws IOException {
        for (int attempt = 0; attempt < 10; attempt++) {
            int length = -1;
            for (int lines = 0; ; lines++) {
                if (lines > 5000) throw new IOException("No picture found in camera stream");
                String line = readLine(input);
                if (line.toLowerCase(java.util.Locale.ROOT).startsWith("content-length:")) {
                    try {
                        length = Integer.parseInt(line.substring(15).trim());
                    } catch (NumberFormatException e) {
                        length = -1;
                    }
                } else if (line.isEmpty() && length > 0) {
                    break;
                }
            }
            if (length < 4 || length > maxBytes) continue;
            byte[] jpeg = new byte[length];
            for (int got = 0; got < length; ) {
                int n = input.read(jpeg, got, length - got);
                if (n < 0) throw new EOFException("Incomplete camera image");
                got += n;
            }
            if (jpeg[0] == (byte) 0xff && jpeg[1] == (byte) 0xd8
                    && jpeg[length - 2] == (byte) 0xff && jpeg[length - 1] == (byte) 0xd9) return jpeg;
        }
        throw new IOException("Camera pictures were damaged");
    }

    private static String readLine(InputStream input) throws IOException {
        StringBuilder line = new StringBuilder();
        for (int next; (next = input.read()) != '\n'; ) {
            if (next < 0) throw new EOFException("Camera stream ended");
            if (next != '\r' && line.length() < 200) line.append((char) next);
        }
        return line.toString();
    }

    static byte[] readFrame(InputStream input, int maxBytes) throws IOException {
        int previous = -1;
        for (int skipped = 0; skipped < 65536; skipped++) {
            int next = input.read();
            if (next < 0) throw new EOFException("Camera stream ended before an image");
            if (previous == 0xff && next == 0xd8) {
                ByteArrayOutputStream jpeg = new ByteArrayOutputStream(65536);
                jpeg.write(0xff);
                jpeg.write(0xd8);
                previous = next;
                while (jpeg.size() < maxBytes) {
                    next = input.read();
                    if (next < 0) throw new EOFException("Incomplete camera image");
                    jpeg.write(next);
                    if (previous == 0xff && next == 0xd9) return jpeg.toByteArray();
                    previous = next;
                }
                throw new IOException("Camera image exceeds size limit");
            }
            previous = next;
        }
        throw new IOException("No JPEG found in camera stream");
    }
}
