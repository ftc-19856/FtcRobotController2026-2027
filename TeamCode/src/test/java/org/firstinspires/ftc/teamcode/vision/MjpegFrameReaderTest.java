package org.firstinspires.ftc.teamcode.vision;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.EOFException;
import java.io.IOException;
import org.junit.Test;
import static org.junit.Assert.*;

public class MjpegFrameReaderTest {
    @Test public void extractsOnlyTheFirstJpegAfterMultipartHeaders() throws Exception {
        byte[] jpeg = {(byte) 0xff, (byte) 0xd8, 1, 2, (byte) 0xff, 0, 3, (byte) 0xff, (byte) 0xd9};
        ByteArrayOutputStream stream = new ByteArrayOutputStream();
        stream.write("--boundary\r\nContent-Type: image/jpeg\r\n\r\n".getBytes("US-ASCII"));
        stream.write(jpeg);
        stream.write("\r\n--boundary\r\n".getBytes("US-ASCII"));
        stream.write(jpeg);
        assertArrayEquals(jpeg, MjpegFrameReader.readFrame(new ByteArrayInputStream(stream.toByteArray()), 100));
    }

    @Test public void skipsAFrameWithBytesMissing() throws Exception {
        byte[] damaged = {(byte) 0xff, (byte) 0xd8, 1, 2, (byte) 0xff, (byte) 0xd9};
        byte[] whole = {(byte) 0xff, (byte) 0xd8, 5, '\n', 6, 7, (byte) 0xff, (byte) 0xd9};
        ByteArrayOutputStream stream = new ByteArrayOutputStream();
        String header = "--boundary\r\nContent-Type: image/jpeg\r\nContent-Length: 8\r\nX-Timestamp: 0\r\n\r\n";
        for (byte[] jpeg : new byte[][] {damaged, whole, whole}) {
            stream.write(header.getBytes("US-ASCII"));
            stream.write(jpeg);
            stream.write("\r\n".getBytes("US-ASCII"));
        }
        assertArrayEquals(whole, MjpegFrameReader.readWholeFrame(
                new ByteArrayInputStream(stream.toByteArray()), 100));
    }

    @Test(expected = EOFException.class) public void rejectsIncompleteFrame() throws Exception {
        MjpegFrameReader.readFrame(new ByteArrayInputStream(new byte[] {(byte) 0xff, (byte) 0xd8, 1}), 100);
    }

    @Test(expected = IOException.class) public void boundsFrameMemory() throws Exception {
        MjpegFrameReader.readFrame(new ByteArrayInputStream(new byte[] {
                (byte) 0xff, (byte) 0xd8, 1, 2, 3, 4, (byte) 0xff, (byte) 0xd9}), 5);
    }

    @Test(expected = IOException.class) public void boundsSearchForMissingJpeg() throws Exception {
        MjpegFrameReader.readFrame(new ByteArrayInputStream(new byte[70000]), 100);
    }
}
