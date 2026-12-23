package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

public class CameraCalibrationTest {
    @Rule public final TemporaryFolder folder = new TemporaryFolder();

    @Test public void savesEachPipelineAndKeepsTheOther() throws Exception {
        File file = new File(folder.getRoot(), "camera");
        assertNull(CameraCalibration.load(file, 2));
        CameraCalibration.save(file, 2, new CameraCalibration(2100, 14.6, 88));
        CameraCalibration.save(file, 0, new CameraCalibration(1500, 22, 95));
        CameraCalibration.save(file, 2, new CameraCalibration(1800, 12.3, 80));
        CameraCalibration tags = CameraCalibration.load(file, 2), pollen = CameraCalibration.load(file, 0);
        assertEquals("new CameraCalibration(1800, 12.3, 80)", tags.code());
        assertEquals("new CameraCalibration(1500, 22.0, 95)", pollen.code());
        assertEquals(1, folder.getRoot().list().length);
    }

    @Test public void damagedOrOutOfRangeFilesAreRejected() throws Exception {
        for (String text : new String[] {"pipeline2.exposure=1800\n", "pipeline2.exposure=x\npipeline2.lcgain=5\npipeline2.brightness=9\n",
                "pipeline2.exposure=9000\npipeline2.lcgain=5\npipeline2.brightness=9\n",
                "pipeline2.exposure=900\npipeline2.lcgain=NaN\npipeline2.brightness=9\n"}) {
            File file = folder.newFile();
            try (FileWriter writer = new FileWriter(file)) { writer.write(text); }
            assertThrows(IOException.class, () -> CameraCalibration.load(file, 2));
        }
    }

    @Test public void savingReplacesADamagedFile() throws Exception {
        File file = folder.newFile();
        try (FileWriter writer = new FileWriter(file)) { writer.write("pipeline2.exposure=\\uZZZZ\n"); }
        assertThrows(IOException.class, () -> CameraCalibration.load(file, 2));
        CameraCalibration.save(file, 2, new CameraCalibration(1800, 12.3, 80));
        assertEquals("new CameraCalibration(1800, 12.3, 80)", CameraCalibration.load(file, 2).code());
    }

    @Test public void eachAutoRemembersItsOwnViewUntilThatPipelineIsRecalibrated() throws Exception {
        File file = new File(folder.getRoot(), "camera");
        CameraCalibration.save(file, 2, new CameraCalibration(1800, 12.3, 80));
        CameraCalibration.save(file, 0, new CameraCalibration(1500, 22, 95));
        assertTrue(Double.isNaN(CameraCalibration.loadView(file, "Blue", 2)));
        CameraCalibration.saveView(file, "Blue", 2, 61);
        CameraCalibration.saveView(file, "Blue", 0, 70);
        CameraCalibration.saveView(file, "Red", 2, 40);
        assertEquals(61, CameraCalibration.loadView(file, "Blue", 2), 0);
        assertEquals(40, CameraCalibration.loadView(file, "Red", 2), 0);
        assertEquals("new CameraCalibration(1800, 12.3, 80)", CameraCalibration.load(file, 2).code());

        CameraCalibration.save(file, 2, new CameraCalibration(1700, 12, 82));
        assertTrue(Double.isNaN(CameraCalibration.loadView(file, "Blue", 2)));
        assertTrue(Double.isNaN(CameraCalibration.loadView(file, "Red", 2)));
        assertEquals(70, CameraCalibration.loadView(file, "Blue", 0), 0);
    }
}
