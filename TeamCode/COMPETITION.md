# BIOBUZZ integrated modes

Select an AUTO in Competition. Each preselects its own color TELEOP; it does
not start it. Auto is **live by default**, including motion on DOWN + PARK.

## Preload Auto and full-match rehearsal

| Competition mode | Rear flush against | Start (X, Y inches, heading) | End goal |
|---|---|---|---|
| RED AUTO - UP | C1 audience | +62, −12, 180° | stay |
| BLUE AUTO - UP | D6 far | −62, +12, 0° | stay |
| RED AUTO - DOWN + PARK | C6 far | −62, −12, 0° | A5: −40, −58, 0° |
| BLUE AUTO - DOWN + PARK | D1 audience | +62, +12, 180° | F2: +40, +58, 180° |

UP/DOWN names refer to the initial [reset](https://ftc-resources.firstinspires.org/ftc/archive/2027/event/field-reset),
not sensed tilt. The two plans in PreloadAuto rotate 180° for Blue. Using the
team's 144 in field, 10 in rear offset and 16 in width, put the localization
center 12 in onto your own half from the center seam (4 in gap at nearest edge).
Nose square to end wall, facing inward. Check the actual envelope, especially
DOWN clearance to the FLOWER at the next seam, the entire route, and partner
traffic. Confirm no overlap with the FLOWER scoring volume or LOADING ZONE.
Recheck against the [manual](https://ftc-resources.firstinspires.org/ftc/archive/2027/game/cm-html)
§§9.3, 10.4, 10.5.4, G304, G401, G403 and G417 and the event field.

- UP spins Pollen immediately at START. DOWN waits 8 s by default (PreloadAuto
  → DOWN_DELAY_SEC, 1–12 s, sampled in INIT). No bumper override. Both routines
  require a confirmed UP in this OpMode (INIT counts). Wheel spin alone does not
  mean authorization. DOWN skips remaining pulses and parks at 16 s or after
  10 s of volley time if no UP signal arrives; other faults can abort motion.
  STOP on unexpected motion, wrong tilt estimate or obstructed lane.
- Volley uses the Pollen theory target (~41.23 ft/s at these starts), not
  the previous B1/E6 targets. Aim for four Pollen wheel loads, not four
  attempts. Each feed pulse lasts up to 250 ms: collector 65%,
  Nectar transport (default 50%), Pollen kicker 70%, Nectar flywheel OFF.
  UP observations and Pollen within ±4% of target each settle for 250 ms
  in parallel. Loss of speed or fresh conflicting two-tag geometry cuts
  a pulse short; missing frames alone do not. Allow 400 ms for transport before
  retrying. Count distinct on-speed Pollen detector dips during feed or
  within 700 ms afterward. On load four stop feeding and spin 350 ms longer
  within the volley deadline. Five consecutive pulses without a load abort
  after that detection window (no park on abort). Check loads vs pulses
  in feedGate and verify exits on video; dips are not confirmed exits.
- DOWN stops shooting, drives forward 22 in to |X|=40, settles, strafes robot
  right 46 in toward its alliance wall to |Y|=58 and stops. The 8 in side
  overhang should put part of the chassis over the loading tape. Check against
  [official setup §8.3](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide).
  No obstacle sensing. Loss of pose/link, loop gaps >200 ms, failed wheel or
  route checks, timeouts or 29 s cutoff latch ABORT, not automatic retries.
  These are loop checks, not independent hardware cutoffs. Use DS STOP.

Test in stages with rated, guarded hardware:

1. Empty, immobilized, launchers physically disabled. Enable DS 30 s timer.
   Press A during AUTO INIT and verify DRY before START. Live camera, simulated
   speed/arrival phase ordering only. No powered sequence, synthetic flight
   samples or pose checkpoint. Real Pinpoint still seeds; TeleOp is NOT dry.
2. Separately test empty DOWN park only with a clear lane and STOP ready.
   Check forward then right and physical overlap. Check empty UP spin-up, then
   supervised feed metering before attempting a full loaded cycle.
3. Full test: new INIT at selected wall with exactly four staged POLLEN.
   Verify readback, aim, launch area, driver and partner plan. START 30 s AUTO;
   verify stopped outputs. During the 8 s transition keep robot motionless,
   confirm preselected TELEOP and INIT only if no twitch. Compare handoff to
   actual endpoint. At TELEOP signal START with neutral controls (both wheels
   spin when valid), drive 120 s, then STOP. 150 active seconds, 158 elapsed.
   Archive both flight pairs and video. Do not reset or move between modes.

### Check CELL gate before running loaded

Select a Limelight AprilTag pipeline with 3D enabled, 3.25 in tags and an upright
image. This gate uses camera-space tag positions, not MegaTag or Pinpoint fusion.
Measured lens in R: forward 7 in, left 0, height 3 in, pitch 45° up, yaw/roll 0.
With the chassis level, camera coordinates (right, down, optical) give height
3 + (optical − down)/√2 and forward 7 + (optical + down)/√2 in inches.

At each wall start, check INIT telemetry with both actual tilt states. Require
the correct cluster (RED UP 34–37, RED DOWN 30–33, BLUE UP 42–45, BLUE DOWN
38–41), ≥2 distinct tags, forward 48–52 in, lateral within 11 in, heights
42–46 in with ≤3 in spread and stable over 250 ms (≥3 distinct frames,
120 ms freshness). These are provisional **apparent tag** windows, not CELL
mouth heights. At Red C1 on Dec 30, 71/75 UP frames had ≥2 matching tags;
observed Z 42.53–44.71 in and forward 48.49–50.78 in. DOWN had no matches
in 75 frames (not a DOWN height calibration). Other starts assume symmetry.
Check CELL gate, stable frames, tag height min/max, forward, camera age,
Feed gate and Feed / Active. No tags, one tag, stale images or wrong IDs cannot
establish UP. After confirmation, these gaps and camera faults retain UP for
the rest of this run, including across START. Look for **Held UP** in CELL gate
and CSV cellGate; cellUp is the remembered authorization, not visibility.
Conflicting fresh two-tag geometry revokes it until reacquired. A tip that
removes the tags entirely can go unseen: STOP if the target is no longer UP.
Rehearse with DRY first. Do not adjust during AUTO.

### Experimental HIVE observer (RED and BLUE TELEOP only)

With a valid field pose, check **HIVE / Red**, **HIVE / Blue** and
**HIVE / Experimental** during INIT or driving. Audience UP means the +X end,
Far UP the −X end. UNKNOWN until three consecutive agreeing predictions;
held includes age since the last confirmation, not a new observation. Each
TeleOp starts empty. No classifier output goes to Auto, aiming, feed, or drive.

HivePreview reads the first JPEG from 172.29.0.1:5800 on a background thread
at most five times per second, without changing pipelines. Assumes upright
uncropped 4:3, [3A FOV](https://docs.limelightvision.io/docs/docs-limelight/getting-started/hardware-comparison)
54.5° × 42°, the mount above and accurate Pinpoint. HiveVision compares
grayscale edges against both projected tilt hypotheses and a level reference.
The weights are a shared logistic fit, not calibrated real-world probabilities.
Validate both tilt directions from both ends, drive past and turn away. Compare
against a human, check loop time and verify re-acquisition. Blur, motion lag,
wrong field seed, partial occlusion, camera overlays or blocked USB may mislead it.

Host reproduction from FtcRobotController (JBR, no added dependencies):

    $pkg = 'java/org/firstinspires/ftc/teamcode/vision'
    & "$env:JAVA_HOME/bin/javac.exe" -d TeamCode/build/hiveSim "TeamCode/src/main/$pkg/HiveVision.java" "TeamCode/src/test/$pkg/HiveSim.java"
    & "$env:JAVA_HOME/bin/java.exe" -cp TeamCode/build/hiveSim org.firstinspires.ftc.teamcode.vision.HiveSim fit
    & "$env:JAVA_HOME/bin/java.exe" -cp TeamCode/build/hiveSim org.firstinspires.ftc.teamcode.vision.HiveSim

Fit prints weights (not auto-installed). Test uses the embedded weights and
writes TeamCode/build/hive-views.png. The simulator projects simplified 3D
rails rounded from the team's CAD-derived hive-panels.json, not photoreal
panels or physical tip dynamics. Separate route seeds, both independent tilts,
pose jitter, clutter, occlusions, transitions and absent targets. The visibility
proxy is projected rim coverage; it cannot establish actual line of sight.

### Pollen Bar Calibration

Active biobuzz dev: Control Hub servo 1 = shooterRot1, NOT pollenRot (port 5).
Check wiring and clearance first; preview starts at saved UP or 0.500, not measured.
Use the standalone calibration OpMode with the linkage disengaged for the first
unknown command. It does not start drive or flywheels.

1. START on port 1. D-pad up/down cycles ports 0-5; release controls after selection.
   After Apply, shooterRot1 holds its last applied target across previews and
   port switches until STOP. Switching stops a CR jog and disables PWM on other
   tested positional ports. Unconfigured ports cannot be commanded.
   Port 0 testIntake and port 3 pollenKicker are configured CR: hold LB then
   press left/right for -/+12% power. Release either to stop; timeout checked
   in the loop at 200 ms. Release direction before retrying. If the servo is
   actually positional, even a small power command can jump near center.
2. Positional: D-pad left/right previews a 0.005 step. Hold LB and tap A to apply.
   The first applied command can jump. Keep LB held and tap left/right to jog.
   Last applied is separate from preview. SDK PWM status is polled twice a second;
   it is not electrical or position feedback. Other positional
   ports are identification only (0.47-0.53); never assume these limits are safe.
3. Only on shooterRot1: X marks applied UP, Y marks DOWN. Avoid mechanical stops.
   RB + B saves the pair on the Hub. Check “Saved”; STOP. No automatic sweep.
4. RED/BLUE TELEOP: UP (0.10) after START, hold gamepad 1 B for DOWN (0.43),
   release for UP. If B was held at START, release once to arm it. INIT shows
   the active pair. Earlier experimental saves are ignored; saving a new pair
   in this version overrides both defaults. No bar commands if hardware is missing.
   TeleOp may spin both flywheels! Calibration and AUTO do not share this button.

## Gamepad 1

- Left stick is field-centric from your alliance wall, regardless of chassis heading.
  Up goes across the field (Red +Y toward Blue; Blue −Y toward Red). Right goes
  toward the audience (+X) for Red, toward the scoring table (−X) for Blue.
  Check Pinpoint heading at INIT. Missing heading pauses translation until a live
  pose returns; center the stick during recovery. Translation is limited to 75%,
  manual yaw to 50%; mixed commands normalize at saturation.
- Only the right stick commands chassis rotation. Releasing it requests zero
  turn even while translating; there is no automatic heading correction.
- **Both flywheels spin at TeleOp START if both targets are valid**, never INIT. Hold RB for one second to
  switch both off/on; release before another toggle. Driver Station STOP ends the mode.
- Pull LT past halfway to toggle the center collector (65%) and Nectar kicker
  (50% initially; Dashboard Sorter → NECTAR_TRANSPORT_DUTY, 0–1).
  Release below 20% before toggling again. LT transport works even with flywheels
  toggled off. With flywheels on, collecting can launch Nectar without RT.
- In RED/BLUE TELEOP, hold RT to run both kickers (Pollen 70%, Nectar 30%
  when LT is off; Nectar stays at transport duty when collecting).
  Releasing RT stops Pollen; Nectar continues if collecting. LT off while holding
  RT leaves both kickers running until RT release. RT never starts the collector.
  Start with controls neutral: RT held at START feeds immediately, even if
  flywheels are off, idling or missing a valid target. No release is needed
  after a speed change. Turret travel warnings are advisory:
  check aim, actual wheel speed and CELL tilt yourself before feeding.
- RED/BLUE TELEOP use the same provisional theory as Theoretical Shooter below,
  not a fixed 41 ft/s or learned Shot Lab speed. X selects Pollen (initial) or
  Nectar. D-pad up/down trims only that wheel by ±0.5 ft/s per press, up to ±7.5.
  A zeroes its trim. Trims survive RB toggles but start at zero each new OpMode.
  Release LB before trimming: LB + X is stationary pose recovery.
  [Shot Lab](SHOT_LAB.md) still has Follow and its separate training controls.
- Gamepad 2 is unused. Use the separate tuning modes for calibration and gains.

## Video and machine data (no labels needed)

RED/BLUE TELEOP, RED/BLUE AUTO and live Theoretical Shooter create a new
CSV + JSONL pair in `/sdcard/FIRST/shot-flights/` at INIT, named by mode,
time and a unique suffix. Recording samples start with the first active loop.
No Spotter connection, classification or acknowledgement required. These files
do not enter Shot Lab's review queue, model, or practice data. Dry-run Auto
can create empty files. Dry-run Theoretical Shooter does not record.

1. Record a side view externally. Include the **Video clock (ms)** on the
   display briefly at the beginning and end, or record a clearly identifiable
   isolated shot for alignment. Retain the original video and note the run filename.
2. Check **Flight CSV**, **Shot journal** (saved/detected) and **Last flywheel dip**.
   A dip is a suspected load on the spinning shooter wheel. It is NOT an intake
   detection, kicker command, confirmed exit or score. Pollen normally looks
   for consecutive low RPM readings; off-speed Pollen and Nectar also need a
   current rise. A jam can trigger it. Changing targets, rapid shots, unavailable
   current and long loops can miss it. The continuous CSV is useful either way.
3. After STOP, allow writes to drain before cutting power. Copy the pair with
   `adb pull /sdcard/FIRST/shot-flights ./shot-flights`. Keep the matching
   video alongside it. No automatic video capture or frame synchronization.
4. For each JSONL `id`, take the last intact line. First write = detection;
   second = same event with up to 700 ms recovery (shorter on STOP).
   Match to CSV by `runId`, `wheel`, `sampleMs`. `videoMs` is monotonic ms from
   first recording loop, not INIT, wall time or exact contact time. For example,
   if the filmed clock reads 3000 ms at video time 5 s, inspect near video time
   10 s for a dip at 8000 ms. Display lag, sensor cadence and confirmation
   delay matter; find actual exit in the frames. Check drift on long clips.

CSV: one row per wheel per loop, including detector decision (`hit` means
detected dip), RPM, target, motor amps, duty, kicker, collector, battery voltage,
drive requests/powers, Pinpoint status, field pose, range and commanded turret yaw.
NaN means missing. Motor current isn't pack current. Event traces use relative
ms, wheel surface ft/s and motor A. Theory records separately preserve predicted
ball ft/s (`theoryFps`), baseline wheel ft/s, trim, release height, elevation,
transfer and assumed CELL height. Neither an encoder nor a prediction measures
ball exit speed. The legacy outcome fields stay UNKNOWN/unreviewed.

Intake analysis: use one CSV row per distinct `intakeVideoMs` in a run. Each
intake sample is shared across both wheel rows and held between reads. Capture
on duty changes, otherwise at most 25 Hz while running and for 500 ms after,
then at most 4 Hz idle. `intakeReadMs` measures the four sequential reads;
check it against `loopMs` for Hub overhead. No shot detection is needed.

- Compare `collectorDuty` and `nectarKickerDuty` with `collectorTicksPerSec`,
  `nectarKickerTicksPerSec`, `collectorAmps`, and `nectarKickerAmps`.
  Speed is signed encoder ticks/s, not surface speed. Confirm both encoders
  work on an empty run. Current is a load proxy, not torque or ball detection.
- Compare empty running against video of individual intake events at the same
  duty. A short dip with a current rise may be a passing ball; sustained low
  speed with elevated current at unchanged duty may mean binding. If Nectar
  duty goes to zero while collecting, check the collector latch and transport duty.
  No automatic jam detection or reversal. Stop promptly if jammed.

Background writers have bounded queues. CSV syncs on detection and periodically
(about 250 ms when storage keeps up); 100,000 rows maximum per run. The event
writer syncs each revision. Abrupt power loss may lose the tail. Check for
dropped rows, storage errors and available space. Archive old runs regularly.

## Shared theory control and Calibration → Theoretical Shooter

The calibration mode uses the same sticks, LT, guarded RB and automatic aim,
but keeps its RT speed checks and makes no match checkpoint writes. **Calibration only:** in INIT, rear at RED B1
(below) or mirrored BLUE E6;
tap D-pad left for RED or right for BLUE to seed once. To keep an established
Pinpoint pose instead, hold both bumpers while choosing. Verify placement.
START with clear mechanisms: both wheels spin if both calculations are valid.
X selects which offset to edit (initially pollen); up/down add/subtract
0.5 ft/s, up to ±7.5 per wheel. A zeros just that offset. Both wheels keep tracking.

Each loop uses the horizontal range from each pivot to the selected CELL.
`Turret.idealBallMMPS` takes horizontal distance and vertical rise in mm and
release elevation in degrees above horizontal (not turret yaw or HIVE tilt).
Wheel ft/s = ideal ball mm/s ÷ 304.8 ÷ ball-to-wheel speed ratio + offset.
Dashboard **ShotTheory** assumes a center 59.55 in above the tiles, release
16 in, pitch 70°, ratio 0.40 Pollen and 0.42 Nectar. Measure actual release
height and pitch, and compare at several stationary positions. No drag, spin,
chassis velocity or automatic CELL-up check. A point crossing isn't a score.

In all three modes graph each wheel's **Wheel baseline**, **Trim**, **Flywheel surface target**
and **Flywheel surface estimate** (ft/s). At RED B1 or BLUE E6 expect ~42.55 Pollen and ~42.04 Nectar
before trim. Target changes under 0.05 ft/s are held to avoid resetting regulation.
With the driver switch ON, both wheels idle at 25 ft/s for |field X| ≤ 20 in
(independent of Y and turret range). Outside, each uses theory + trim. For a
range outside 20–80 in use 41 ft/s + trim; clamp out-of-band commands to
38–50 ft/s. In RED/BLUE TELEOP these speed modes never inhibit RT.
Missing pose or invalid theory parameters pause both wheels; they resume
automatically on recovery unless the driver deliberately toggled OFF.
RT ignores turret angle. Only Theoretical Shooter requires both flywheels
enabled in THEORY mode and an RT release after a speed block to re-arm.
LT always runs Nectar transport with the collector, including in idle, with
invalid aim, and with flywheels off. This can launch Nectar without RT.
Check actual wheel speed and aim before feeding.

Match CSV appends controlState, feedGate, per-wheel speedMode, theoryBlock,
trimFps and inTravel. While AUTO targets a CELL, it also snapshots cellGate,
cellUp, pipeline, cameraAgeMs, tag counts, stableFrames and tag geometry in
inches. n/a, -1 or NaN denote unavailable camera fields. A command is not a
measured ball exit. DRY does not write simulated measurements.

### Theoretical Shooter only: disconnect checks

Requires a connected Driver Station, gamepad 1, fresh Limelight updates (tags
not required) and neutral sticks/triggers to start. Theoretical Shooter
requests SDK STOP on Limelight USB detach, camera age >250 ms, DS peer loss,
gamepad loss/reassignment, or a 200 ms loop or active-input packet gap. It
does not restart on reconnect. Idle pads can go quiet; a new sequence number
means another gamepad packet, not proof the physical controller is healthy.
The monitor requests STOP independently; zero commands are issued by the
OpMode thread when it can run. This isn't a guaranteed hardware cutoff.

First check with the drive secured, no game pieces and launchers disabled
physically. In INIT **hold A while selecting alliance** and verify **DRY RUN -
INHIBITED** before START. Otherwise STOP. Release controls, START, exercise
sticks (no motor commands), press B to inject a simulated stop. Confirm the
mode ends and requires a new INIT. This checks the stop path, not USB delivery.
In a separate dry run verify an actual controller disconnect, with the robot
still immobilized. Don't reproduce a powered collision.

Check Android logcat and FIRST/matchlogs/Match-0-Theoretical_Shooter.txt
for TheoryGuard START, 10 Hz samples, STOP reason and END. Save before the
next run overwrites it. Samples show loop stage, local packet/loop age,
stick inputs, last issued drive powers (not measurements), and camera age.
Look for the first anomaly relative to USB detach and impact. Driver Station
logs/video are needed to compare physical stick release to received input.

## Turret aiming in TeleOp

Both turrets track even with flywheels off. Positive field X selects audience,
negative X selects non-audience. At X=0 keep the last side (initially audience).
Alliance selects the HIVE, independent of robot Y. Check the field origin first.
ShotGeometry mirrors the measured red audience target (+20, -12) inches.
HiveAim Dashboard offsets are inches forward/left from Pinpoint's robot origin:
pollen (+4, 0), nectar (-4, 0), provisional. Both assume 0 degrees faces forward.
Compare required vs commanded headings: turn the chassis if either required
heading exceeds +/-75 degrees. Positive (CCW) yaw commands a servo position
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

Each AUTO seeds its fixed start from the table once on the first ready
Pinpoint sample. No Dashboard or
button required. Wait for **Auto start: Readback matches start** (within
1 inch and 2°). This checks the write, not physical placement. If it fails,
STOP, check placement and re-init. START and sensor recovery never reseed.

Neither TeleOp writes an automatic start. B1/E6 remain calibration starts only.

While stationary with neutral sticks in TeleOp INIT or active TeleOp, hold LB first,
then press exactly one button:

- X writes the incoming snapshot. Use only if the robot is still at that exact
  pose. It must match the alliance and be at most 150 s old. The displayed
  recovery point stays fixed even as this run saves new checkpoints.
- Y writes a known physical reference. First set MatchPose in Dashboard:
  REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = RED,xIn,yIn,headingDeg (or BLUE).
  Use measured field F values, not a robot-relative displacement. Default is blank.

Check the live reading after a write. Unexpected speed and out-of-field positions
are reported, not rejected. Missing, non-ready or non-finite samples suspend
field translation and theory targets. Translation can resume on the next healthy
sample; hold RB for 1 s to restart flywheels once valid. No vision correction.
Snapshots can belong to a previous match. Preferences update once per second
while running and on Stop, not during INIT. Disk writes are asynchronous.

## Bench acceptance (not yet hardware verified)

1. Complete the staged checks above. For stationary handoff use UP with empty
   guarded mechanisms and drivetrain secured; expect powered spin and feed
   attempts in live AUTO. Initialize same-color TELEOP without moving.
2. Compare live and saved poses and check the handoff deltas without pressing anything.
   Repeat with a known displacement between modes. Do not restore the old point.
3. Check opposite alliance, expiry, and app restart. Confirm that no stale
   snapshot is applied automatically. Check X readback while stationary at the saved pose.
4. With rated, guarded launchers empty and triggers released, expect both wheels to
   spin at START if valid. Verify the two wall predictions above. Hold RB 1 s to
   disable. Check wheel coast-down. Up adds 0.5 to Pollen; X then down subtracts
   0.5 from Nectar. A resets Nectar only. X then A resets Pollen. Both flywheels
   and kickers should remain off. STOP if unexpected.
5. In Theoretical Shooter DRY RUN at Red B1 (180°) or Blue E6 (0°), stick up
   should show negative Drive request / Left; stick right should show negative
   Drive request / Forward. While translating, verify Drive request / CCW stays
   zero with the right stick centered, changes with right-stick input and returns
   to zero on release. Check travel and yaw sign before live driving.
6. With empty, guarded mechanisms check LT alone, RT alone, overlapping and releasing
   one at a time. Confirm STOP zeros all outputs. Verify turret sign/travel before feeding.

Host regression check: compile src/test/java/.../MatchPoseCheck.java against
TeamCode debug classes, RobotCore runtime, Dashboard runtime and android.jar;
run org.firstinspires.ftc.teamcode.MatchPoseCheck with java -ea on that classpath.
