# Fixed Turret Intake Shooter

Select **Fixed Turret Intake Shooter** under TeleOp. INIT maps and configures
hardware, initializes the IMU, and sets motor power to zero. It sends
no servo position/PWM commands, no nonzero motor power, and no turret position
command. Turret reference capture and holding begin only after START.

- **Left stick** moves the robot relative to its chassis by default. Click the
  left stick during INIT to toggle field-centric drive. In field-centric mode,
  point the robot in the desired forward direction before START.
- **Right stick X:** turn (right stick right turns clockwise).
- Starter and Fixed Turret use the same stick mapping and wheel mixing. The
  selected drive mode stays fixed after START.
- Like Starter TeleOp, it resets the Control Hub IMU yaw at START and leaves
  the Pinpoint field position unchanged.

- **X:** toggle intake/transfer motor `intake` between **-1.0** and off.
- **Y:** independently toggle shooter motor `shooter` between encoder velocity
  PIDF at its configured maximum speed (same negative direction) and off.
  Set `ShooterVelocity.SPEED_FRACTION` in Panels to reduce speed; see
  [SHOOTER_PIDF.md](SHOOTER_PIDF.md) for gains and target/actual speed telemetry.
- Both start **off**. Holding a button cannot repeatedly toggle, and buttons
  held across START must be released and pressed again before switching on.
- Turret motor `turret` holds the encoder position captured at START, using
  `RUN_TO_POSITION`, BRAKE and a maximum holding power of **0.2**. No encoder
  reset or turret home movement is performed; its encoder must be connected.
- **Hold A** to open the blocker once the flywheel is within 3% of its active
  target for 80 ms. The blocker closes whenever the wheel leaves this range
  and reopens after recovery if A is still held. Releasing A or switching the
  shooter off closes it immediately. An unreachable target keeps it closed.
- The blocker stays unpowered during INIT and is commanded closed at START.
  The default open and closed positions are 0.0 and 0.50.

`Servo.getPosition()` is the last commanded value, not measured angle. This
mode does not change servo PWM endpoints, range scaling or direction. Adjust
the blocker positions in `ShooterSize` if the actual mechanism
requires different endpoints. If direct commands still produce no physical
motion, inspect the configured servo port, connection and power.

The turret stays fixed relative to the chassis in both drive modes.
It does not use vision or command the hood. STOP brakes the drivetrain, zeros
all three mechanism motor powers and commands the blocker closed after an active
run. Cancelling INIT without pressing START leaves the blocker untouched. The -1 intake/shooter
directions match the user's existing `TestIntakeTransferShooter` working copy.
That staged/uncommitted file is preserved separately from this new mode.

Servo API reference: [FTC Servo.getPosition](https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.2.0/com/qualcomm/robotcore/hardware/Servo.html).
