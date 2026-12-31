package org.firstinspires.ftc.teamcode.opmode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RobotConfig;

/** Stops the upper transfer wheels when sustained current indicates a backed-up intake. */
@Configurable
public final class TransferStage2 {
    public static volatile double FORWARD_POWER = 0.65;
    public static volatile double LOAD_AMPS = 2.5;
    private static final double STARTUP_SECONDS = 0.20;
    private static final double OVERLOAD_SECONDS = 0.12;

    private enum State { OFF, INTAKING, LOADED, OUTTAKING, FEEDING }

    private final DcMotorEx motor;
    private State state = State.OFF;
    private boolean loaded;
    private boolean shooterWasOn;
    private double forwardSince;
    private double overloadSince = Double.NaN;
    private double amps = Double.NaN;

    TransferStage2(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(DcMotorEx.class, RobotConfig.TRANSFER_STAGE_2_MOTOR));
    }

    TransferStage2(DcMotorEx motor) {
        this.motor = motor;
        if (motor == null) return;
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    void update(boolean intakeOn, boolean outtake, boolean shooterOn, boolean blockerOpen, double now) {
        if (motor == null) return;
        if (shooterOn && !shooterWasOn) loaded = false;
        shooterWasOn = shooterOn;

        double power = FORWARD_POWER;
        if (!Double.isFinite(power) || power == 0) {
            stop();
            return;
        }
        power = Math.max(-1, Math.min(1, power));
        if (outtake) {
            loaded = false;
            set(State.OUTTAKING, -power);
        } else if (!intakeOn) {
            stop();
        } else if (blockerOpen) {
            loaded = false;
            amps = motor.getCurrent(CurrentUnit.AMPS);
            set(State.FEEDING, power);
        } else if (loaded) {
            set(State.LOADED, 0);
        } else {
            if (state != State.INTAKING) forwardSince = now;
            amps = motor.getCurrent(CurrentUnit.AMPS);
            double threshold = LOAD_AMPS;
            if (now - forwardSince >= STARTUP_SECONDS && Double.isFinite(amps)
                    && Double.isFinite(threshold) && threshold > 0 && amps >= threshold) {
                if (Double.isNaN(overloadSince)) overloadSince = now;
                loaded = now - overloadSince >= OVERLOAD_SECONDS;
            } else {
                overloadSince = Double.NaN;
            }
            if (loaded) set(State.LOADED, 0);
            else set(State.INTAKING, power);
        }
    }

    private void set(State next, double power) {
        state = next;
        if (next != State.INTAKING) overloadSince = Double.NaN;
        if (next == State.OFF || next == State.OUTTAKING) amps = Double.NaN;
        motor.setPower(power);
    }

    void stop() {
        if (motor != null) set(State.OFF, 0);
    }

    void addTelemetry(Telemetry telemetry) {
        if (motor == null) {
            telemetry.addData("Transfer stage 2", "Motor not found: " + RobotConfig.TRANSFER_STAGE_2_MOTOR);
        } else {
            telemetry.addData("Transfer stage 2", state);
            if (Double.isFinite(amps)) {
                telemetry.addData("Transfer current / limit (A)", "%.2f / %.2f", amps, LOAD_AMPS);
            }
        }
    }
}
