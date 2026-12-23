package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.vision.LimelightCalibrator;
import org.firstinspires.ftc.teamcode.vision.LimelightCameraPreview;

import java.util.ArrayList;
import java.util.List;

/**
 * Run on a practice field to find and save the camera's exposure and gain for tags and POLLEN. The
 * autos start from these. Never maps or commands a motor or servo; works in INIT and after START.
 */
@TeleOp(name = "Camera Calibration", group = "Test")
public final class CameraCalibrationOpMode extends OpMode {
    private Limelight3A limelight;
    private LimelightCameraPreview preview;
    private LimelightCalibrator calibrator;
    private boolean previousLeft, previousRight, previousA, previousX;

    @Override public void init() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
        limelight.start();
        preview = LimelightCameraPreview.start(limelight);
        calibrator = new LimelightCalibrator(limelight, PedroPollenShootAndPark.MIN_AREA_PERCENT);
        calibrator.select(HiveGardenAuto.HIVE_PIPELINE_INDEX);
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousA = gamepad1.a;
        previousX = gamepad1.x;
    }

    @Override public void init_loop() { loop(); }

    @Override public void loop() {
        if (gamepad1.dpad_left && !previousLeft) calibrator.select(HiveGardenAuto.HIVE_PIPELINE_INDEX);
        else if (gamepad1.dpad_right && !previousRight) calibrator.select(RobotConfig.POLLEN_PIPELINE_INDEX);
        else if (gamepad1.a && !previousA) calibrator.calibrate();
        else if (gamepad1.x && !previousX) calibrator.save();
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousA = gamepad1.a;
        previousX = gamepad1.x;

        telemetry.addLine("No motors or servos move. D-pad left: tags | right: pollen | A: calibrate | X: save");
        boolean pollen = calibrator.pipeline() == RobotConfig.POLLEN_PIPELINE_INDEX;
        telemetry.addLine(pollen
                ? "Place one pollen 4-5 ft away and press A. Check the box on that ball before saving with X."
                : "Park where the auto checks the hive, with the tags in view, then press A.");
        calibrator.addTelemetry(telemetry);
        showTarget(pollen);
        preview.addTelemetry(telemetry);
        telemetry.update();
    }

    private void showTarget(boolean pollen) {
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != calibrator.pipeline() || result.getStaleness() > 150) {
            telemetry.addData("Camera sees", "waiting for a picture");
        } else if (pollen) {
            telemetry.addData("Camera sees", result.isValid() ? String.format(java.util.Locale.US,
                    "a target %.1f across, %.1f up (deg), area %.3f%%", result.getTx(), result.getTy(), result.getTa())
                    : "no target");
        } else {
            List<Integer> ids = new ArrayList<>();
            if (result.getFiducialResults() != null) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) ids.add(tag.getFiducialId());
            }
            telemetry.addData("Camera sees", ids.isEmpty() ? "no tags" : "tags " + ids);
        }
    }

    @Override public void stop() {
        if (preview != null) preview.close();
        if (calibrator != null) calibrator.close();
        if (limelight != null) limelight.stop();
    }
}
