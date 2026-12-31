# Starter Bot setup

This implementation is based directly on FTC SDK v12. Configure these hardware
names on the Driver Station:

| Name | Device |
| --- | --- |
| `frontLeftMotor` | Front-left drive motor |
| `backLeftMotor` | Back-left drive motor |
| `frontRightMotor` | Front-right drive motor |
| `backRightMotor` | Back-right drive motor |
| `imu` | Control Hub IMU |
| `pinpoint` | goBILDA Pinpoint |
| `intake` | Intake motor |
| `transferStage2` | Upper transfer motor, on a REV Hub motor port |

The shared drivetrain reverses both left motors and runs all four drive motors
without encoders, with brake behavior at zero power. Verify wheel directions on
blocks before driving. It assumes the Control Hub logo faces up and its USB ports
face forward; update the `RevHubOrientationOnRobot` values in `MecanumDrive` if
the hub is mounted differently.

All four competition TeleOps default to robot-centric drive at each INIT. Click
the left stick on gamepad 1 during INIT to toggle field-centric drive. Check the
selection on the Driver Station before pressing START. It stays fixed for the run.
Starter and Fixed Turret use the robot's heading at START as field forward.
Blue and Red Pedro Turret use Pinpoint to drive away from the alliance wall when
you push the stick up. Without a valid starting pose they use the Hub IMU and
the direction the robot faces at START.

In `Starter TeleOp`, the left stick translates, the right stick X axis turns,
and A toggles the optional intake motor.

Competition autos home the turret in INIT. It turns left to the standoff,
checks the contact a second time, then returns 98.5° to straight ahead.
Wait for **Turret home READY** before starting a shooting auto. TeleOp INIT
keeps the turret unpowered. After START, tap LT in either Pedro Turret mode
or Fixed Turret Intake Shooter to home it again. The blocker closes and
shooter power is paused during homing. With a trusted Pinpoint pose, Pedro
Turret resumes aiming at the selected hive as soon as it verifies the standoff.
If homing fails, check clearance and tap LT to retry.
Pedro Turret can aim up to 180° clockwise or 90° counterclockwise from
straight ahead. Check clearance and cable slack through that full travel
before enabling aim.

Blue and Red Pedro Turret share the last flower arm target with autonomous.
Auto INIT always raises the arm and saves **Up**. TeleOp INIT shows the saved
target and leaves the servo unpowered. The arm can sag during that time.
At START the servo moves halfway between Up and Down for 0.30 seconds, then to the
saved target (up by default). B toggles the target through the same midpoint.
The target survives a Robot Controller restart. The Driver Station's **Flower
command** and the `TeleOpFlower` log show the requested position. The servo
does not report the arm's actual angle.

Hold A to feed in either Pedro Turret or Fixed Turret. The blocker opens once
the wheel stays within 3% of its active target for 80 ms. It closes if the
wheel leaves that range, the shooter turns off, or you release A. Keep holding
A for the blocker to reopen automatically after the next speed recovery.
Blue and Red Pedro Turret choose the nearer hive cell using Pinpoint field
position. Drive past the midpoint between the cells by 2 inches to switch.
With a valid aim, the blocker waits for the turret to be within 6 degrees of
the selected cell as well as for the wheel to be up to speed.

Blue and Red Pedro Turret TeleOp show what `transferColor` sees: yellow or not,
red/green/blue, hue and distance. Logcat has every color reading under the tag
`TransferColor` while the intake runs or the blocker is open.

Blue and Red Pedro Turret TeleOp can also be driven from Panels. Add the
**First Gamepad** widget to the dashboard and keep it visible. Its sticks and
buttons do the same as Driver 1's gamepad, in INIT too, and both work at once.
The robot stops driving if Panels disconnects, but the intake and shooter stay
as they were, so keep the Driver Station within reach.

In Blue and Red Pedro Turret TeleOp, the upper transfer runs with intake.
It pauses when motor current meets the stall threshold for 120 ms after
a 200 ms startup grace period. Hold LB to reverse and clear the pause.
Running the intake with the blocker open also clears the pause and keeps the
transfer running. The Driver Station shows the stage state and the measured
current. In Panels, tune `TransferStage2.LOAD_AMPS` from its initial 5.0 A
using readings from the robot at the configured power, and check
`TransferStage2.FORWARD_POWER` (0.65 initially). Change its sign if the
upper rollers feed backward. Current sensing uses the motor power port.

The Pinpoint uses a forward-tracking pod on X and a strafe-tracking pod on Y.
This code preserves the starter robot's measured convention: forward motion must
increase X, and right motion must increase Y. If either is reversed, change the
corresponding encoder direction in `PinpointOdometry` before autonomous testing.

Pod offsets in `RobotConfig` are measurements from the starter branch. Run
`Pod Offset Calibration` after any mechanical change. Rotate the robot by hand
with the pods touching the floor, then copy stable candidate values into
`RobotConfig`. Confirm them with `Odometry Test`; if rotation-induced drift
doubles instead of shrinking, reverse the sign of that offset.

`Intake And Return` retains the measured starter-branch target of X = -52.2552
inches and right Y = +54.5694 inches. Confirm the direction and target at low
speed after validating both axes with `Odometry Test`.

## Two Flower Auto

Place the rear of the 18-inch robot flush against the end wall. Point the turret
straight ahead. Measure from the field centerline to the **center of the robot**.

| Driver Station auto | Rear against | Center from midline | Pedro X, Y, heading |
| --- | --- | --- | --- |
| Blue Two Flower Auto | Wall opposite the audience | 11 inches toward Blue | 83, 135, 270° |
| Red Two Flower Auto | Audience wall | 15 inches toward Red | 57, 9, 90° |

Wait for Pinpoint READY during INIT. At START the robot moves forward while
shifting 4 inches away from the midline and spinning up the flywheel. It waits
at the calibrated position, (87, 120) for Blue or (53, 20) for Red, until aimed
and within 3% of the target speed for 80 ms. If either check still fails six
seconds after START, the robot skips feeding and heads to park. All three
batches use `PollenShotSpeed.AUTO_POLLEN_PERCENT` (56% by default).

Before each flower pickup, the robot stops the shooter and closes the blocker.
Blue holds the shooting pose and checks the hive with Limelight pipeline 2
before leaving for the next flower. From the opposite shooting pose, it
drives out past the flower before turning.
It reverses the intake with the arm up for
0.35 seconds, stops the intake and lowers the arm. It waits 0.70 seconds
before driving to the flower. The servo has no angle feedback. Adjust
`FlowerPickup.CLEAR_BALL_SECONDS` and `FlowerPickup.LOWER_SECONDS` in Panels
as needed. The intake runs forward when the robot starts creeping in.
The quick wiggle on contact has separate timing.

During INIT, check **Clear / lower (s)** and **Flower 2 approach X (in)**.
Blue reaches (96, 24) before starting a separate slide to (86, 24) for the second pickup. It keeps
facing the end wall until it backs out and slides away from the midline.
Use `FlowerPickup.BLUE_SECOND_SHIFT_INCHES` in Panels to adjust this correction
from 0 to 12 inches toward the midline. Red keeps its original pickup positions.
The default Blue correction is 10 inches. On the simulator's standard field
with perfect odometry, use 0 for X 96. A `CONTACT` message means the robot
stopped moving at the flower. Check that balls entered the intake, too.

Blue uses each check to choose where to shoot the next flower batch.
Blue tag IDs 38–45 seen in two frames select the shooting pose on the viewed side.
Fresh frames with zero Blue tags select the other side. An inconclusive
check keeps the current shooting side and the robot proceeds to the flower. Red uses the preload pose for the first flower
batch and the opposite pose for the second. Leave Pedro Turret TeleOp on
Automatic to use the final position after auto.

The robot parks at the far end of its loading zone. The front-right wheel
targets 6 inches from the alliance wall and 5 inches inside the end tape.
The center targets are (129.87, 24.28, 90°) for Blue and (14.13, 119.72, 270°)
for Red. Check actual wheel placement and wall clearance on the field.
