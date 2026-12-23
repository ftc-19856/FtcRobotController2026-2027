package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.vision.LimelightExposureTuner;

/**
 * Runs the turret calibration during INIT in each competition autonomous, then sets up the camera
 * for the light in those that ask for it.
 */
abstract class TurretHomingAuto extends OpMode {
    private TurretHoming turretHoming;
    private LimelightExposureTuner camera;
    private int[] cameraPipelines;
    private int finalPipeline;
    private boolean cameraStarted;
    private boolean previousA, previousY;
    private boolean stopped;

    @Override public final void init() {
        stopped = false;
        camera = null;
        initAuto();
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, RobotConfig.TURRET_MOTOR);
        turretHoming = new TurretHoming(turret, RobotConfig.TURRET_STANDOFF_DEGREES);
        turretHoming.start(getRuntime(), PedroHiveTurretAim.TURRET_TICKS_PER_DEGREE);
    }

    @Override public final void init_loop() {
        turretHoming.update(getRuntime());
        turretHoming.addTelemetry(telemetry);
        if (camera != null) {
            // After homing, so the turret isn't moving through the picture.
            boolean again = gamepad1.a && !previousA;
            boolean remember = gamepad1.y && !previousY;
            previousA = gamepad1.a;
            previousY = gamepad1.y;
            if (!turretHoming.active() && (!cameraStarted || again || remember)) {
                cameraStarted = true;
                camera.tune(getClass().getName(), remember, finalPipeline, cameraPipelines);
            }
            camera.addTelemetry(telemetry);
            telemetry.addLine("Camera: A checks the light again | Y remembers this view as normal light");
        }
        initAutoLoop();
    }

    @Override public final void start() {
        turretHoming.cancel();
        turretHoming.addTelemetry(telemetry);
        if (camera != null) {
            camera.finish();
            if (!cameraStarted) camera.useSaved(finalPipeline, cameraPipelines);
        }
        startAuto();
    }

    @Override public final synchronized void stop() {
        // Two Flower can finish parking before the SDK's final stop callback.
        if (stopped) return;
        stopped = true;
        try {
            if (turretHoming != null) turretHoming.cancel();
            stopAuto();
        } finally {
            if (camera != null) camera.close();
        }
    }

    /** Call in initAuto: set these pipelines up from Camera Calibration in INIT, ending on finalPipeline. */
    protected final void tuneCamera(Limelight3A limelight, int finalPipeline, int... pipelines) {
        camera = new LimelightExposureTuner(limelight);
        this.finalPipeline = finalPipeline;
        cameraPipelines = pipelines;
        cameraStarted = false;
        previousA = gamepad1.a;
        previousY = gamepad1.y;
    }

    /** Call after switching pipelines while running, to use the settings found in INIT. */
    protected final void useTunedCamera(int pipeline) {
        if (camera != null) camera.apply(pipeline);
    }

    protected final boolean turretCentered() {
        return turretHoming.state() == TurretHoming.State.READY;
    }

    protected abstract void initAuto();
    protected abstract void initAutoLoop();
    protected abstract void startAuto();
    protected abstract void stopAuto();
}
