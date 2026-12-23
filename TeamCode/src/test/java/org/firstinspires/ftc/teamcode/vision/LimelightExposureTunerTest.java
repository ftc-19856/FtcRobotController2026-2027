package org.firstinspires.ftc.teamcode.vision;

import org.junit.Test;

public class LimelightExposureTunerTest {
    @Test public void sdkStopAfterParkingDoesNotResubmitCameraCleanup() {
        LimelightExposureTuner tuner = new LimelightExposureTuner(null);
        tuner.close();
        tuner.close();
        tuner.tune("Two Flower Auto", false, 2);
        tuner.apply(2);
    }
}
