package org.firstinspires.ftc.teamcode;

/** Hardware names and robot-specific measurements. */
public final class RobotConfig {
    public static final String FRONT_LEFT_MOTOR = "frontLeftMotor";
    public static final String BACK_LEFT_MOTOR = "backLeftMotor";
    public static final String FRONT_RIGHT_MOTOR = "frontRightMotor";
    public static final String BACK_RIGHT_MOTOR = "backRightMotor";
    public static final String INTAKE_MOTOR = "intake";
    public static final String TRANSFER_STAGE_2_MOTOR = "transferStage2";
    public static final String SHOOTER_MOTOR = "shooter";
    public static final int PEDRO_SHOOTER_REDUCTION_PERCENT = 3;
    public static final String TURRET_MOTOR = "turret";
    // Positive angles are counterclockwise as viewed from above.
    public static final double TURRET_STANDOFF_DEGREES = 98.5;
    public static final double TURRET_CLOCKWISE_LIMIT_DEGREES = 180;
    public static final double TURRET_COUNTERCLOCKWISE_LIMIT_DEGREES = 90;
    // Device type is being confirmed; the intake autonomous does not map the hood.
    public static final String HOOD = "hood";
    public static final String TRANSFER_COLOR_SENSOR = "transferColor";
    public static final String BLOCKER_SERVO = "blocker";
    public static final String FLOWER_INTAKE_SERVO = "FlowerIntake";
    // The five-turn servo moves 0.90 degrees per µs over the default 600–2400 µs range.
    private static final double FLOWER_INTAKE_DEGREES_PER_POSITION_UNIT = 1800 * 0.90;
    // The old Up was 30° beyond the default upper pulse. Use the preceding turn.
    // Move 90° toward higher pulses from the previously tested 15° trim.
    public static final double FLOWER_INTAKE_UP =
            1.0 + (30.0 + 100.0 - 15.0 + 90.0 - 360.0) / FLOWER_INTAKE_DEGREES_PER_POSITION_UNIT;
    public static final double FLOWER_INTAKE_DOWN =
            FLOWER_INTAKE_UP - 225.0 / FLOWER_INTAKE_DEGREES_PER_POSITION_UNIT;
    public static final String SHOOTER_SIZE_SERVO = "shooterSize";
    public static final String IMU = "imu";
    public static final String PINPOINT = "pinpoint";
    public static final String LIMELIGHT = "limelight";
    public static final String LIMELIGHT_IP = "172.29.0.1";
    public static final int POLLEN_PIPELINE_INDEX = 0;
    public static final double ROBOT_LENGTH_INCHES = 18.0;
    public static final double ROBOT_WIDTH_INCHES = 18.0;

    // X pod: positive is left of the tracking point.
    public static final double PINPOINT_X_OFFSET_INCHES = -0.752;
    // Y pod: positive is forward of the tracking point. Calibrated as -1.769 while the
    // strafe pod's direction was reversed; flipped along with it. Re-run Pod Offset
    // Calibration to confirm.
    public static final double PINPOINT_Y_OFFSET_INCHES = 1.769;

    private RobotConfig() {
    }
}
