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

In Blue and Red Pedro Turret, the flower servo stays unpowered during INIT.
At START it commands the midpoint (0.50) for 0.30 seconds, then up (1.00),
as in autonomous INIT. RT moves through the same midpoint on the way down
or up. The Driver Station's **Flower command** and the `TeleOpFlower` log
show the requested position. The servo does not report the arm's actual angle.
Hold A to feed in either Pedro Turret or Fixed Turret. The blocker opens once
the wheel stays within 3% of its active target for 80 ms. It closes if the
wheel leaves that range, the shooter turns off, or you release A. Keep holding
A for the blocker to reopen automatically after the next speed recovery.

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

Check the start coordinates and wait for Pinpoint READY during INIT. The robot
fires the preloads before driving. It then moves away from the wall and midline
before turning toward the first flower. Leave Pedro Turret TeleOp on Automatic
to use the final position after auto.

The wall shot starts at 60% (1,380 ticks/s) and needs field tuning. Adjust
`BLUE_WALL_PRELOAD_PERCENT` or `RED_WALL_PRELOAD_PERCENT` in Panels under
`PollenShotSpeed` before INIT. Both later shots use `AUTO_POLLEN_PERCENT`
(56% by default).
