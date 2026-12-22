package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Runs the turret calibration during INIT in each competition autonomous. */
abstract class TurretHomingAuto extends OpMode {
    private TurretHoming turretHoming;

    @Override public final void init() {
        initAuto();
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, RobotConfig.TURRET_MOTOR);
        turretHoming = new TurretHoming(turret, RobotConfig.TURRET_STANDOFF_DEGREES);
        turretHoming.start(getRuntime(), PedroHiveTurretAim.TURRET_TICKS_PER_DEGREE);
    }

    @Override public final void init_loop() {
        turretHoming.update(getRuntime());
        turretHoming.addTelemetry(telemetry);
        initAutoLoop();
    }

    @Override public final void start() {
        turretHoming.cancel();
        turretHoming.addTelemetry(telemetry);
        startAuto();
    }

    @Override public final void stop() {
        if (turretHoming != null) turretHoming.cancel();
        stopAuto();
    }

    protected final boolean turretCentered() {
        return turretHoming.state() == TurretHoming.State.READY;
    }

    protected abstract void initAuto();
    protected abstract void initAutoLoop();
    protected abstract void startAuto();
    protected abstract void stopAuto();
}
