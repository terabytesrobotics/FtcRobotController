# BIOBUZZ integrated modes

Select RED AUTO or BLUE AUTO in Competition. Each requests preselection of
its matching TELEOP; verify the name before INIT. It does not start TeleOp.
Auto is stationary: no route or start pose has been validated. Red and blue
use the same robot-relative controls, not mirrored sticks. Alliance scopes pose recovery.

## Gamepad 1

- Left stick: translate. Right stick X: yaw. No drive-enable bumper.
- Left trigger: proportional center collector. RB: toggle both flywheels together.
- Right trigger: feed both while held and enabled (pollen 70%, nectar 30%).
  No automatic firing or speed, aim or tilt interlock. Verify the selected CELL is up before feeding.
- D-pad up/down after TeleOp START: ±0.5 ft/s per press for **both wheels**,
  from 45.0 ft/s, clamped at 37.5 and 52.5. Check **Flywheels** on telemetry.
  Set the speed with wheels off or on. RB preserves the selected speed;
  each new OpMode starts off at 45.0. The target is wheel surface speed, not
  ball speed or a hardware rating. Each wheel uses its own closed-loop control.
  Automatic turret aim stays on; learned speeds cannot override manual selection.
  [Shot Lab](SHOT_LAB.md) still has Follow and its separate training controls.
- Gamepad 2 is unused. Use the separate tuning modes for calibration and gains.

## Automatic heading in TeleOp

Both turrets track even with flywheels off. Positive field X selects audience,
negative X selects non-audience. At X=0 keep the last side (initially audience).
Alliance selects the HIVE, independent of robot Y. Check the field origin first.
ShotGeometry mirrors the measured red audience target (+20, -12) inches.
HiveAim Dashboard offsets are inches forward/left from Pinpoint's robot origin:
pollen (+4, 0), nectar (-4, 0), provisional. Both assume 0 degrees faces forward.
Compare required vs commanded headings: turn the chassis if either required
heading exceeds +/-60 degrees. Positive (CCW) yaw commands a servo position
below 0.5. Verify clearance on both mounts before using the expanded travel.
With no live reading or an undefined bearing, hold the last command.

## Field pose handoff

The competition constructor configures Pinpoint without resetting it. Legacy modes
still reset the device: **don't initialize a debug mode between Auto and TeleOp**.
TeleOp uses the live Pinpoint reading immediately, without confirmation. The
first healthy reading is compared with the previous run's recent same-alliance
snapshot. Handoff time, distance and signed heading difference are diagnostics,
not corrections. Check the live estimate at INIT; READY alone cannot establish
where the robot was physically placed.

An Auto routine can pass a measured field F Pose2D to BioBuzzAuto to seed
Pinpoint once during INIT. Neither stationary Auto assumes a start pose yet.
Use the measured reference below until those poses are known.

While stationary with neutral sticks in INIT or active TeleOp, hold LB first,
then press exactly one button:

- X writes the incoming snapshot. Use only if the robot is still at that exact
  pose. It must match the alliance and be at most 150 s old. The displayed
  recovery point stays fixed even as this run saves new checkpoints.
- Y writes a known physical reference. First set MatchPose in Dashboard:
  REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = RED,xIn,yIn,headingDeg (or BLUE).
  Use measured field F values, not a robot-relative displacement. Default is blank.

Check the live reading after a write. Unexpected speed and out-of-field positions
are reported, not rejected. Missing, non-ready or non-finite samples suspend
field navigation only until the next healthy sample. No vision correction.
Snapshots can belong to a previous match. Preferences update once per second
while running and on Stop, not during INIT. Disk writes are asynchronous.

## Bench acceptance (not yet hardware verified)

1. With the drivetrain secured and launchers empty, guarded and rated, verify
   no motion from AUTO. At a measured nonzero reference, use LB then Y in INIT.
   For the Shot Lab wall marks only, use RED,62,-36,180 or BLUE,-62,36,0.
   Verify the pose, start, stop, and initialize same-color TELEOP without moving.
2. Compare live and saved poses and check the handoff deltas without pressing anything.
   Repeat with a known displacement between modes. Do not restore the old point.
3. Check opposite alliance, expiry, and app restart. Confirm that no stale
   snapshot is applied automatically. Check X readback while stationary at the saved pose.
4. With RB untouched and triggers released, check both wheel targets start
   at 45.0. Tap up 16 times (52.5), down 31 times (37.5), then up 15 times
   (45.0). Both flywheels and kickers should remain off. STOP if unexpected.
5. Verify manual drive without a Pinpoint reading, stop behavior, and turret sign/travel
   before testing the flywheel. Compare recovery against TurretPIDControl at equal RPM.

Host regression check: compile src/test/java/.../MatchPoseCheck.java against
TeamCode debug classes, RobotCore runtime, Dashboard runtime and android.jar;
run org.firstinspires.ftc.teamcode.MatchPoseCheck with java -ea on that classpath.
