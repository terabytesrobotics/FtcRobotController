# BIOBUZZ integrated modes

Select RED AUTO / BLUE AUTO or RED TELEOP / BLUE TELEOP in Competition.
Auto is stationary: no route or start pose has been validated. Red and blue
use the same robot-relative controls, not mirrored sticks. Alliance scopes pose recovery.

## Gamepad 1

- Left stick: translate. Right stick X: yaw. No drive-enable bumper.
- Left trigger: proportional center collector. RB: toggle nectar flywheel.
- Right trigger: feed nectar while held and enabled (no at-speed interlock).
- D-pad up/down: +/-10 gearbox RPM from 1134. Left/right: +/-5 degrees
  of turret command, limited to +/-15. B centers. Pollen and its feeder stay off.
- Gamepad 2 is unused. Use the separate tuning modes for calibration and gains.

## Field pose handoff

The competition constructor configures Pinpoint without resetting it. Legacy modes
still reset the device: **don't initialize a debug mode between Auto and TeleOp**.
READY does not prove the origin. Check the live estimate every INIT, including
after Auto. Untrusted localization blocks field navigation, not manual driving.

While stationary with neutral sticks in INIT or active TeleOp, hold LB first,
then press exactly one button:

- A accepts the displayed live pose without writing Pinpoint. Prefer this if
  the robot moved between modes and the live pose reflects that movement.
- X writes the saved pose. Use only if the robot is still at that exact pose.
  Only the last trusted snapshot, same alliance, at most 150 s old is eligible.
- Y writes a known physical reference. First set MatchPose in Dashboard:
  REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = RED,xIn,yIn,headingDeg (or BLUE).
  Use measured field F values, not a robot-relative displacement. Default is blank.

Check for TRACKING. A device fault, invalid sample, implausible jump, or failed
readback requires renewed confirmation. The jump check is a heuristic, not an
absolute position fix. There is no automatic vision correction. Same-alliance
snapshots can still belong to a previous match; never confirm based on age alone.
Preferences are updated once per second while trusted and on Stop; disk writes
are asynchronous, so sudden power loss can lose the newest sample.

## Bench acceptance (not yet hardware verified)

1. With the drivetrain secured and launchers empty, guarded and rated, verify
   no motion from AUTO. At a measured nonzero reference, use LB then Y in INIT.
   Verify the pose, start, stop, and initialize same-color TELEOP without moving.
2. Compare live and saved poses before pressing anything. Confirm live with LB+A.
   Repeat with a known displacement between modes. Do not restore the old point.
3. Check opposite alliance, expiry, and app restart. Confirm that no stale
   snapshot is applied automatically. Check X readback while stationary at the saved pose.
4. Verify manual drive with untrusted pose, stop behavior, and turret sign/travel
   before testing the flywheel. Compare recovery against TurretPIDControl at equal RPM.

Host regression check: compile src/test/java/.../MatchPoseCheck.java against
TeamCode debug classes, RobotCore runtime, Dashboard runtime and android.jar;
run org.firstinspires.ftc.teamcode.MatchPoseCheck with java -ea on that classpath.
