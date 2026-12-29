# Shot Lab | driver + spotter

The driver chooses where to shoot and how fast. The spotter owns the evidence.
A miss is just as important to record as a make. Start with an empty log; no
scripted route, automatic feeding, laptop connection or prior fit is required.

**Shot Lab** is still manual. **Shot Lab - Auto Collect** is a separate,
supervised calibration TeleOp. Only the latter drives and feeds autonomously.

## Auto Collect | unloaded commissioning and recorder

In INIT after alliance selection, open [Dashboard](http://192.168.43.1:8080/dash)
→ Field. Blue is the live Pinpoint center and heading (absent without a
current reading); orange is the staging or shot waypoint, not the CELL.
The audience is at the bottom, blue wall at right. Drive commands are
robot-relative. The field keeps updating after a latched abort until STOP.
Check by hand in INIT only, **without START**: from red B1 (62, −36, 180°),
6 in forward should give (56, −36); then 6 in toward field center laterally
should give (56, −30). Stop if either sign disagrees. Return to the wall
and re-init before any powered test; a correct seed alone proves no direction.

1. Empty the robot, clear the lane and assign an operator to DS STOP. Check
   the physical switch is accessible without entering the path. Verify both
   selected settings are **0** in INIT. No wall preset or no live pose? STOP.
2. Verify the wall seed below. Before motion, check that Flight shows a CSV
   name, not a storage error. Open the Hub's Spotter page and START. Expect WALL_READY and zero
   movement. STOP if you see READY (the normal shot flow) or any motion.
3. On a clear field, hold LB and tap A once. For the first test release LB
   as soon as forward travel starts, before staging. Expect ABORTED and a
   stop. Use DS STOP immediately for unexpected behavior. Do not catch a
   moving robot. After STOP and safe shutdown, check the log and placement.
4. Return to the wall before re-init, choose alliance, verify automatic seed,
   check the browser reconnects and verify zero settings. Repeat, holding LB to
   STAGED only if X moves toward zero, Y and heading stay steady, and physical
   travel agrees. Abort on disagreement, stall, unexpected rotation, or travel
   beyond the staging mark. At STAGED release LB and STOP. Check the rear gap
   independently (about 16 in). Do not progress to shooting on a failed check.

Each Auto Collect INIT starts a separate CSV under FIRST/shot-flights. After STOP,
allow the writer to drain. Retrieve over ADB using
`adb pull /sdcard/FIRST/shot-flights ./shot-flights`. A missing STOP row may
mean an interrupted run. Keep complete lines; the last line may be partial.
No CSV is read by learning. Archive logs periodically; no automatic deletion.

Rows sample at most 20 Hz plus phase, status and sensor transitions. Times
are epoch ms and monotonic ms from recorder creation. Pose, target and errors
use F inches and CCW degrees; error = target minus live (wrapped for yaw).
Pod counts use the normal Pinpoint bulk read. Commands are requested R forward,
left and CCW plus mixed motor powers, not measured motion. Missing pose/target
is NaN; blank counts mean no fresh valid pose. Voltage is sampled when stopped,
when pollen control uses compensation, or on shot capture; check voltageAgeMs
(-1 if unavailable). Check Auto Collect loop timing on the Hub: pollen spin/feed
now uses one voltage read per loop, shared with capture and telemetry.
The 128-row queue drops new samples rather than waiting. Check Flight and the
dropped column. Background flush + sync targets 250 ms and key transitions;
power loss can still lose buffered data. Logging stops at 100,000 rows or on
storage failure, without disabling controls. Host tests are not Hub timing tests.

## Auto Collect | one assisted attempt at a time

Software-tested only. Do not enable an unguarded or unrated mechanism. Validate
guarding, wiring, drive directions, braking, Pinpoint reference, wheel limits,
feeder timing and clearance independently before powered testing. The software
has no obstacle, ball-count, HIVE tilt or actual turret-angle sensor. It assumes
a single staged piece and a clear swept path; it does not collect loose pieces.

1. **Place the robot before selecting alliance.** In INIT, release the D-pad,
   then press left/right to lock RED/BLUE. X selects the wheel. Pick one:

   - **Wall start** (empty robot for first drive check): rear flush against
     the audience wall on **B1** for red, scoring-table wall on **E6** for blue
     (FIRST Fig. 9-5). Center across the tile, not along it: nominal 4 in
     either side and 6 in ahead to the next row seam. Leave 28 in from
     the robot's **left edge** to the inside of its alliance wall. Square using
     two points. Stay stationary: the first healthy Pinpoint reading after
     selection automatically triggers one seed. Wait for “Wall seeded” and
     verify Live F (in, deg). Red: (62, -36, ±180°); blue: (-62, 36, 0°).
     Up and Y no longer reset Auto Collect. Movement, sensor recovery and
     START never reseed. After hand-rolling, return to the marks and verify
     readback before START. For a failed write or wrong setup, STOP, place
     correctly and re-INIT. Look for WALL_REFERENCE or WALL_WRITE_FAILED in CSV.
     This writes Pinpoint, not Dashboard's custom reference. Readback verifies
     the write, not the placement. WallStart assumes a 144 × 144 in field and
     18 × 16 in robot with origin 10 in from rear and 8 in from each side.
   - **Interior**: hold both bumpers when selecting alliance to keep an
     already-established live field pose without writing Pinpoint. Verify
     Interior and release both. Robot-center |X| 40–51 in, 0 < |Y| ≤ 51 in
     on the selected alliance side. START locks the sign of X
     (positive = audience). Re-init to change quadrant or mechanism.
2. Dashboard → AutoShotLab: the selected wheel's POLLEN_ or NECTAR_
   MAX_TARGET_FPS and PULSE_MS default to zero. **Both zero + wall preset**
   permits only the straight staging drive, ending in STAGED until STOP. No
   spin, feed or shot record. Check both values even on a fresh INIT. For
   live attempts set only independently
   validated values; these static settings can persist between runs. START
   snapshots them. The adviser samples at or below the lower of the target cap
   and the existing manual seed. This caps a requested surface speed, not actual
   RPM or duty. Pulse requests must be 1–250 ms; cutoff is polled on control
   loops, not a hardware timer. Neither limit is a mechanical rating.
3. Open the Hub's Spotter page on port 8181. No PIN is needed. Keep it
   polling. Resolve **all** pending entries including previous sessions. Verify
   the proposed field pose, speed, raised CELL and clear lane. Release both
   buttons, then hold gamepad 1 LB and tap A to authorize **one** leg.
   WALL_READY authorizes only 16 in straight forward to (46, -36, 180°)
   or (-46, 36, 0°). No commanded turn, strafe or reverse. More than 1 in
   cross-track or 2° heading error aborts. Stop within 1 in for 350 ms.
   With shooting configured, release both buttons and verify READY and the
   new plan. A fresh LB + A authorizes the normal drive **and shot**.
   Keep LB held until stopped. B, either stick beyond 0.18, releasing LB during
   an attempt, or DS STOP aborts. Abort is latched; stop and re-init. If the
   CELL tips or the lane becomes unsafe, abort immediately.
4. The controller steers directly toward the proposed point (translation
   magnitude ≤0.20, turn ≤0.15 before mixing). It commands zero drive within
   1 in and 2° for 350 ms, then spins only the chosen wheel. It checks requested
   versus limited aim and requires encoder speed within 4% for 350 ms before
   a single feeder pulse. Drive and spin time out at 10 s and 5 s. A dip ends
   the pulse early. Outputs stop before writing. The post-dip trace here is
   **coast-down**, not powered recovery. If the pulse expires without a
   matching shot signature for that wheel, abort with no shot entry and no retry.
   Inspect the feed before re-initializing.
5. Review the exact event in Spotter. A saved make/miss updates the same
   real journal, eligibility rules and quadrant-pooled adviser described below.
   Skip/invalid completes review without adding a trial; a reported jam on the
   waiting attempt latches an abort. Undo restores the pending gate. A correction
   replans while idle or aborts during an attempt. Review alone cannot restart
   movement. Check the next proposal and UP state before repeating step 3.
   The browser cannot arm the robot. Desktop practice cannot drive this mode.

No live finite READY Pinpoint reading, leaving the lane, missing DS peer or
assigned gamepad, no current-session feed acknowledgement within 1.5 s,
or a loop gap over 150 ms inhibits or aborts active operation. Journal errors
inhibit operation. Inspect interrupted attempts before restarting: abrupt power
loss or a failed write can leave an attempt unrecorded. Polling demonstrates
client contact, not human attention. These software checks depend on the SDK
and loop continuing to run; they cannot detect every stale but finite pose,
stuck button, frozen process or hardware fault. Verify disconnect and stop
behavior physically before relying on them.

Host check: after building TeamCode, compile and run
`training/ShotRunCheck.java` with assertions enabled against the debug javac
classes and cached SDK/Gson dependencies. It exercises scripted pose and speed,
real file-backed temporary journals, HTTP sessions/labeling and timeouts, not
the physical robot or FTC event loop.

## First session

1. Use **Calibration → Shot Lab**. Start at a measured corner or any known pose.
   In INIT, gamepad 1 D-pad left selects RED, right BLUE. Check live Pinpoint.
   To seed it while stationary, enter `RED,xIn,yIn,headingDeg` (or BLUE, replacing
   placeholders with measured numbers) in Dashboard → MatchPose →
   REFERENCE_ALLIANCE_X_IN_Y_IN_DEG and tap Y. Verify the readback. Use robot
   center, +X toward audience, +Y toward blue, positive CCW from +X. Practice
   does not save match checkpoints; a reference write **does** change Pinpoint.
   For the same rear-flush wall marks as Auto Collect, use `RED,62,-36,180`
   or `BLUE,-62,36,0`. Manual Shot Lab does not automatically seed.
2. Validate the actual mechanism, guarding, rated speed, travel, aiming sign,
   clear range and stop controls before running. Do not energize an unguarded
   or unrated launcher. Software RPM caps are not mechanical ratings. No
   speed-ready, tilt or alignment interlock: the driver decides when to feed.
3. Start. Check the indicated alliance CELL is visibly up and aim is reachable;
   turn the chassis if necessary. Y is only used in INIT. Start with stationary
   single attempts: spin up, wait for stable measured speed, briefly feed one
   piece, release, let it recover. Confirm one new record per actual shot.
   The spotter can work live on gamepad 2 or the driver can pause to review.
4. Repeat at several nearby speeds (including ones that miss), then change
   distance, side and angle. Try both mechanisms separately. Recheck UP after
   every tip; skip uncertain shots. Use actual speed groups on the display
   to plan the next samples. Revisit the edges and test on a different battery.
   Repeated shots from one spot are not independent validation.
5. Follow is optional. The range summary updates even in manual. As labels
   accumulate, try the baseline and small deviations either side. Recheck
   the active speed **before each feed**: changing range, editing a label or
   losing support can immediately switch between baseline and manual.

## Browser spotter

1. On a trusted practice network, INIT **Shot Lab**. Join the Hub Wi-Fi on
   the spotter device, open `http://<Hub-IP>:8181/` (e.g.
   `http://192.168.43.1:8181/` if that is your Hub address). It connects
   directly without a PIN. Use a current Chrome browser.
   INIT allows history review; LIVE means the driver started the OpMode.
   The server stops with Shot Lab; a new INIT generates a new session.
   If port binding fails, use the gamepad. No Internet service required.
2. Watch the shot first. Match number, wheel, time and distance.
   **Made** or **Missed** implies the CELL was raised. Choose once based
   on the final outcome, regardless of the path the piece took. No follow-up
   details for scored trials. **Skip** records an unknown result;
   **Invalid shot** records a wrong/down CELL, transition, jam or false
   trigger. Neither contributes to the band. The next waiting item appears
   after confirmation. New arrivals don't select themselves over a review.
3. Undo the last action or open History, select an entry, change its
   observation, then save. A/B/X shortcuts work on the live
   feed, not in history. Use one spotter where possible. Conflicting label
   revisions are rejected. After a lost response check History before retrying;
   no edits are queued offline. Old unlabeled rows also appear as waiting.
4. Learning uses the same ShotCurve as the OpMode. Select the wheel and
   use the 20–80 in slider to inspect estimated make chance versus speed.
   The highlighted dot is the supported target, provisional seed, or
   strongest evidence (not a command). Expand All distances for the table. Export CSV downloads the
   latest entries including available trace arrays, not a model or a journal
   import. For practice without a robot use [the local driver](../tools/spotter-demo/README.md).
5. In **Shot Lab → Drive**, gamepad 1 **A** switches both ways between
   Manual and Follow. Your manual RPM is retained; the Follow offset resets.
   Learning shows the driver's wheel, target and actual speed source (including
   provisional or manual fallback). The Pollen/Nectar tabs inspect data only.
6. With the shooter disabled (RB), open **Learning → Choose runs for Follow**.
   Expand a date to inspect individual shots, outcomes and reasons for omission.
   Times are capture times in the browser's local zone, not correction times.
   Tap Included/Excluded to change a past run for both wheels. All runs start
   included. The active run is always included; eligibility checks still apply.
   Manual Shot Lab refits Follow and its advice, not Auto Collect or competition.
   The journal and History retain everything; CSV includes run IDs, eligibility
   and exclusions. The standalone HTML report uses the selected subset.

New runs have a UUID per OpMode initialization. Estimated legacy groups split at
detector CSV start timestamps, clock reversals or gaps over five minutes. They
can merge or split incorrectly if CSVs are missing, clocks change or you pause;
check the shot numbers. Exclusions are local Android preferences
(`shot-lab-follow`), not part of the journal or an exported model. Keep old
detector files alongside the journal so estimated boundaries remain stable.
POST /run accepts only a past run ID, inclusion flag and matching revision in
the active manual session with the shooter disabled. Like labels, these
choices are available to trusted peers on the Hub network, not a motor control.

Shot Lab owns SpotterServer and the same ShotLog used by the gamepads.
Browsers poll every 500 ms; unchanged versions return no body. Changes send
the full snapshot including traces. Test latency and memory on large journals.
POST /label accepts only a known ID, prior edit timestamp and review fields,
not arbitrary samples, motor commands or files. Anyone on the Hub network
can view and label shots. Session IDs prevent stale edits, not unauthorized
access. Use only trusted peers. An accepted correction can
change the Follow speed on the next loop. Never use the browser as a stop
control. Practice uses loopback, a fileless log and a separate driver process;
the Hub has no simulation route. Practice rows are rejected on journal write
and replay. No competition OpMode runs this server.

**Reading the pictures.** Pose is Pinpoint in F (+X down the screen,
+Y right). The two arrows use field yaw plus the respective commanded
turret angles, not shaft feedback. Missing values stay missing. Violet
is a gravity-only prediction from the active pivot and wheel surface speed,
not a detected flight or a score. The dot is the inbound crossing of the
tilted plane; no crossing above the tiles gives a floor point instead.
The outline uses [the provisional opening estimate](../tools/spotter-demo/README.md#geometry-and-scope).
The prediction and dashed head-on theory assume 16 in launch height,
70° pitch and 42% speed transfer unless practice changes the per-shot
settings. These are hypotheses. Robot, practice and Spotter use the same team
XY calibration: red audience (+20, −12) in, mirrored by side and alliance.
Assume this is the center of the tilted plane. Check the physical reference
point and provisional pivots (pollen +4, nectar −4 in forward, zero left).
Neither the overlay nor the prediction enters the fit.

New shots store signed cellXIn/cellYIn. On load, old records with the old
−4/+4 layout and both range and bearing matching the ±20/±13.25 geometry
are reinterpreted from pose and the original command. No write on load.
The old journal row remains; later edits also carry originalRangeIn,
originalRequiredDeg and originalAimErrorDeg. Command, modelFps, theoryFps,
speed and labels are historical. Recalculated aim error still has to pass
the 3° filter. Nonmatching setups are not migrated.

## Suggested test (manual Shot Lab: advisory only)

In DRIVE, choose the wheel, verify the CELL for your side is actually raised
and zero the trim with B. The browser Feed shows a proposed
robot-center X/Y in field inches, field heading in degrees, horizontal pivot
range and wheel surface ft/s. Check the pose readback, physical clearance,
guarding, validated speeds and UP state yourself. Use manual mode and the
normal driver controls if you want to try it. **No automatic driving, speed
change, firing, tilt sensing or interlock.** REVIEW, no pose or nonzero trim
withholds advice. Recheck tilt after a side change. The browser summarizes the next
test under a pending shot so the operator can keep labeling the current one.

The feed recomputes advice on journal or driver-context changes, not on
every inch of driving. It uses ShotCurve's current eligible records, pooled
across positions per wheel. It never inserts a proposed shot. The actual
ShotRecorder event, measured pre-dip speed and subsequent label determine
what counts, even if you ignore the suggestion. The purple prediction,
practice cue and miss direction do not decide success. Only opt-in Follow
uses a band or provisional seed to set speed; suggestions never do.

How ShotAdvisor ranks a finite set of center-aim experiments:

- Cold start: sample the 20–80 in envelope, trying 42 first. Only geometrically
  feasible suggestions survive; the outer lanes do not cover the full envelope.
  Try four candidate speeds spaced 2 ft/s apart at or just below the configured initial wheel speed
  (currently 46, 44, 42, 40). These are sampling choices, **not ratings**.
  Ties follow enumeration order. Desktop practice considers both wheels in
  one selected area; the live driver chooses wheel and confirmed side. Each uses its
  existing target coordinates as described above.
- Sample approaches every 15° out to ±60°. Aim robot forward at the CELL
  from the firing pivot and invert the pivot transform for the robot center,
  so nominal turret turn is zero. Keep only outer lanes 41 ≤ |X| ≤ 50,
  0 < |Y| ≤ 50 in, with both signs matching the selected target. These deliberately narrow sampling
  windows avoid the central area and edges; they are not field rules, a
  route planner, collision guarantees or proof of unobstructed flight.
- Prefer fewer usable same-wheel firing pivots within 12 equivalent inches,
  wider Wilson intervals
  and fewer trials near the proposed range and speed. Reward untested ranges,
  promising but unsupported groups and neighbors of a supported speed.
  Discount already supported ranges, established speeds and consistently
  poor groups. The displayed interval is for the local make probability,
  not confidence in a new position or in the suggested test. Nearby counts
  describe coverage, not an XY-dependent fit. The weights are heuristics,
  not a global optimum. Repeats can be more useful than new positions.
- Pending events reserve the same wheel's local neighborhood and nearby positions
  within 8 in where known. Review the queue if all options are reserved.
  Skips and invalids release reservations without counting. Corrections and
  Undo recompute from the latest rows. The same proposal can return.

### Train locally, share evidence

On the robot select alliance in INIT and drive on the desired X side.
This constrains advice, not recording or driving. Manual shots start with UP
unconfirmed; the spotter confirms it at review. Skip a down or moving target.
The desktop Area selector changes future suggestions without resetting
the practice journal. Real and practice logs are never combined.

The speed fit has one continuous surface per wheel, not four. Each eligible
observation contributes **once**, by measured pivot range and wheel speed.
It already pools even non-equivalent angles at equal distance. The adviser
also shares spatial coverage and pending reservations between equivalent
firing positions. Raw poses, headings, labels and miss directions remain
in their original frames. There is no new XY-dependent velocity fit.

For a recorded position in F, rotate the recorded forward/left offset by
the recorded robot yaw and add it to the center to get pivot P. Let sx
be +1 for audience and −1 for non-audience; sy is +1 blue, −1 red.
Use (sx Px, sy Py) for distances to other normalized pivots. Each mode's
four centers become one point (|CELL X|, |CELL Y|), so subtracting that
common origin cancels in a distance. Never use absolute robot coordinates:
a cross-center observation must retain its signed displacement. Missing
pose or target metadata cannot reserve a spatial location; known range and
speed may still reserve their neighborhood. A reflected direction would transform
as atan2(sy sin h, sx cos h); a single reflection reverses yaw handedness.
Advice instead constructs a physical target ray and applies the actual
robot pivot offsets in F. No 90° field rotation is assumed.

This assumes symmetric targets in both modes. Verify UP state, pivot
offsets, field clearances, servo travel, wheel calibration and equivalent
shots on each physical CELL; obstructions, spin and left/right mechanism
bias may break symmetry. Inspect the original observations by area before
trusting shared settings. The heuristic neither certifies routes nor learns
that every point at a given range is equally good.

## Controls

| Gamepad 1 in DRIVE | Action |
|---|---|
| Left stick, right stick X | Robot-relative translate, yaw |
| X while stopped spinning | Switch pollen / nectar; resets trim and offset |
| RB / RT | Toggle selected wheel / hold to feed its kicker while enabled |
| LT | Proportional center collector |
| A | Toggle manual (default) / Follow: supported band, provisional training seed, then manual fallback. Resets speed offset. |
| D-pad up/down | Manual or no usable prediction: +/−25 gearbox RPM on either wheel (~0.41 ft/s). With a learned speed: +/−0.5 ft/s offset, limited to ±5. |
| D-pad left/right | +1° CCW / −1° trim (±15° trim, ±60° total commanded heading). |
| B | Zero speed offset and aim trim |
| LB | Hold for center collector 65%, pollen kicker 70%, nectar kicker 30%, even when flywheels are off. Does not start flywheels. Release to return to LT/RT control. Release LB after START or REVIEW before using it. |
| Right stick click (R3) | Enter/leave REVIEW: stop drive, collector, spin and feed. Release triggers and center sticks before resuming. |

**Spotter: gamepad 2 live, or gamepad 1 in REVIEW.** The arrow identifies
the selected record in a five-row window. Selection stays put as shots arrive.
RB jumps to latest; up/down selects older/newer. Verify the number and wheel.

- A = made, B = missed. Both confirm the CELL was up. Re-select and change anytime.
- X skips a duplicate, invalid, down or uncertain shot and clears UP.
  Historical yes/no labels also imply UP when loaded, without rewriting the
  journal. Correct any exceptions with Skip or Invalid; explicit invalid
  notes still exclude a row. Pending shots never count.
- Each change saves immediately and refits on the Hub. Use LB in REVIEW to
  export a fresh report after corrections. Wait for the export message.

## Independent Pollen and Nectar speed tuning

Dashboard → **PollenVelocity** or **NectarVelocity** changes only that wheel on the
next loop in Shot Lab and integrated modes. Manual/Follow selects a speed; these adjust
how it is held. Defaults are experimental, not hardware-validated limits.

- `kP`: 0.0015 duty per RPM. Within ±4% of target,
  use an 80 ms time-constant exponential average for feedback only. Outside,
  use raw RPM for spin-up/recovery. Reset the filter on stop, invalid readings,
  target changes and gaps over 150 ms. Detection still uses the raw speed.
- `FEEDFORWARD`: 0.70 duty at 2835 RPM, scaled linearly by target RPM when
  uncalibrated. With a saved sweep, multiply its duty by FEEDFORWARD / 0.70
  before pollen voltage scaling. Range 0–1; negative kP, invalid duty or
  nonfinite tuning commands zero output. Zero feedforward does not disable P.
- **PollenVelocity only:** `kI` defaults to 0.001 duty/(RPM·s). The controller adds
  kI × filtered RPM error × elapsed seconds between consecutive in-band samples,
  limited to ±`I_LIMIT` (0.08 = eight duty percentage points, range 0–1).
  It freezes through shot dips, cannot wind up further into saturation and
  clears on stop, invalid feedback, target change, or a bad/over-150 ms interval.
  Set kI or I_LIMIT to 0 to clear and disable trim. Nectar remains P + feedforward.
- **Voltage settings under PollenVelocity:** `REFERENCE_VOLTS` (12 V) is the
  assumed voltage of the fallback or saved sweep; old sweeps do not store voltage.
  `VOLTAGE_COMP` (0–1, default 1) blends from no compensation to
  reference / filtered battery voltage, limited to a 0.85–1.15 multiplier.
  Smoothing time constant: 250 ms. Invalid/missing voltage bypasses scaling.
  The multiplier applies to feedforward only. Final duty always stays in [0,1].
  Set both VOLTAGE_COMP and kI to 0 to compare with the prior controller.
- Graph Pollen / Flywheel surface estimate (raw), Feedback, and Flywheel
  surface target in ft/s together. Compare motor duty, feedforward, P and
  I correction, Voltage multiplier and Battery / Voltage (V) separately.
  Check hold noise and recovery under comparable
  conditions. Lower duty variation in replay does not prove lower exit-speed
  variation. TurretPIDControl keeps its own gamepad-tuned control loop.
- Both motors now use 1:1 gearboxes (28 ticks/rev, nominal 6000 RPM)
  and 10T:10T chains. The former 1134 RPM × 2.5 Nectar target is now
  2835 RPM × 1.0. Nectar ignores the old 3.7:1 duty sweep; its next
  ShooterRPMCalibration sweep saves under nectar-1to1. Pollen's key stays
  pollen-1to1. Detection remains wheel-specific; recheck Nectar on hardware.

## Diagnosing a missed shot (manual Shot Lab)

Check **Detector CSV** in INIT for a filename. After START, each detector call
for each wheel is saved to `/sdcard/FIRST/shot-flights/detector-*.csv`, even
if no shot is detected. It is diagnostic only: never imported into Spotter
or training. No extra sensor reads. The asynchronous writer syncs about every
250 ms; wait for it to drain after STOP. Check the dropped count, file errors
and 100,000-row limit. Abrupt power loss can lose the tail. Retrieve with
`adb pull /sdcard/FIRST/shot-flights ./shot-flights`.

For comparison, note the wheel and actual count. Run empty at a steady target,
then try separately counted singles with gaps. Leave speed unchanged through
recovery. Filter by wheel and compare `sampleMs` (monotonic detector time),
`targetRpm`, `rpm`, `amps` and `enabled` in order. Missing samples use NaN,
not zero. Replay those inputs independently per wheel. `armedBefore` and
the baseline columns describe the state entering the sample; `dropPctTarget`
and `riseAmps` are instantaneous changes. `dipSeen` and `riseSeen` include
prior samples in the window. Look for STABILIZING/OFF_SPEED, GAP, TARGET_CHANGE,
WAIT_CURRENT, WAIT_RPM, WINDOW_EXPIRED or REFRACTORY instead of HIT. A kicker
command is context, not proof a piece passed through.

## What counts as evidence

- **Both wheels:** arm after 100 ms within 4% of target. Require recovery and
  250 ms between events. Changed target, invalid RPM, disable or gaps over
  150 ms disarm. Store the last steady speed and duty with detection pose/time.
  Buttons, kicker activity and STOP never create records by themselves.
  This is a load signature, not proof of exit. Reject jams or false triggers.
- **Pollen (RPM_DIP):** start below 96% of target, require a second reading
  still below 97% within 100 ms, at a distinct time. At least one must drop by 3%
  of target from the smoothed steady RPM (25% weight on each new steady
  sample). Current is logged, not required. The CSV baseline is smoothed;
  the shot's learning speed uses the earlier average below when available.
- **Manual pollen only (RPM_DIP_OFF_SPEED):** If the wheel settles below
  target, also check the prior 150–300 ms (at least three samples, spread
  ≤5% of mean, mean 80–98% of target). Require two samples more than 4%
  below that mean within 100 ms, at least one down 5%, and a ≥0.15 A rise
  over the local mean. Reset on gaps over 100 ms, target changes or bad
  inputs. Uses the local mean as pre-dip speed and duty at detection.
  No kicker trigger. The same 250 ms lockout and 5% learning cutoff apply.
  Mark a witnessed miss Missed; skip uncertainty or flag a jam/false trigger.
  A load is not proof of exit. Auto Collect never uses this fallback.
- **Nectar (RPM_CURRENT, also older pollen records):** within 100 ms of
  the last steady sample require both a drop of at least 6% of target outside
  the steady band and a rise of at least 1 A above smoothed steady current,
  in either order. Invalid current disarms this detector.
  Thresholds are provisional. Compare empty runs and counted singles at
  multiple speeds; brief dips can be missed and sustained drag can look like a shot.
- **Distance:** horizontal inches from each pivot to the existing HiveAim
  target, not robot-center or 3D slant range. Robot center X selects side;
  alliance selects Y. Pivot offsets and target geometry are provisional. Aim
  error is commanded (after travel limit) minus nominal bearing, not measured
  servo position. Check signs and offsets on the actual robot.
- **Continuous fit:** work in 20–80 horizontal inches and measured wheel
  ft/s, separately for each wheel and practice aim depth. A scored review
  requires finite positive speeds, measured within 5% of command, aim error
  ≤3° and no invalid flag. Keep other rows for history only. No theory,
  suggested speed, predicted crossing or unreviewed shot counts as a result.
  A shot's weight is the product of two compact kernels: (1−u²)² for |u|<1,
  zero otherwise. Divide distance error by 5 in and speed error by 1.8 ft/s.
  A miss adds to weight W but not make weight M. Estimate (M+0.5)/(W+1);
  withhold below W=0.5. Display raw nearby counts separately. Approximate
  95% Wilson bounds use M and W as fractional counts. This is a conservative
  weighting heuristic, not validated coverage, especially for repeated shots.
- **Band:** evaluate only between locally observed speeds, checking at
  ≤0.125 ft/s spacing. Require ten eligible shots within 5 in, five nearby
  trials at each speed, W≥4, estimated probability ≥75% and lower bound
  above 50%. Trim each contiguous span to endpoints with at least two
  makes within 3 in and 0.25 ft/s. Require width >0.5 ft/s and recheck
  the midpoint. Use the center of the widest supported span. No bridging
  disconnected spans; no width inferred from one repeated speed.
- **Provisional (manual Shot Lab Follow):** without a band pick the highest
  local lower bound with M≥1.25 and two makes within 3 in and 1 ft/s.
  This is an experiment, not a competition target. Otherwise use manual RPM.
  Dashboard and exported charts sample the fit every inch; neighboring rows
  share observations. Follow queries exact range. Sub-3 RPM changes within
  the same source are held to avoid resetting detection on pose jitter;
  loss of support still falls back immediately. Selection can switch when
  competing peaks change rank. All scales and acceptance thresholds are
  provisional, not validated operating limits.
- **Competition:** RED/BLUE TELEOP and AUTO load the journal at INIT.
  Robot.aimAtAllianceHive selects a speed for each wheel independently with
  zero exploration. Stationary Autos still don't aim or fire. Missing or
  unreadable data, missing pose, unsupported range, aim error >3° or invalid
  RPM uses the existing manual target. D-pad still adjusts that fallback.
  The learned target replaces only the desired speed, not the previous RPM
  → duty calibration or feedback. Both use 10:10 with
  nominal 96 mm wheels. Check Speed source and actual vs target in telemetry.
  This does not detect CELL tilt: verify UP before feeding.

## Take the notebook home

INIT shows the Hub journal path. Example (substitute the actual directory):

```
adb pull /sdcard/FIRST/settings/biobuzz-shots-v1.jsonl
adb pull /sdcard/FIRST/settings/shot-lab.html
```

Open the **exported** HTML locally, select the wheel and inspect individual
points and the table. CSV exports both wheels with the latest labels. The raw
UTF-8 journal is append-only: one full JSON object per record or edit, last
line per UUID `id` wins, original order retained. Missing optional measurements
are omitted. No synchronization service. Back it up before changing the
hardware, geometry or encoder calibration; archive the old journal off the
active filename with OpModes stopped to start fresh. Sessions otherwise pool.
Read errors are reported; an unreadable row disables competition learning
until repaired. Training recovers readable rows. Writes and refits happen
synchronously on events, not continuously. Monitor loop time for large logs.

- `timeMs` and `editedMs`: Hub wall-clock Unix ms (0 edit time until labeled).
  `reviewed` distinguishes skip from pending; legacy unknowns default to pending.
  `trace` contains [relative ms, encoder surface ft/s] samples from −300
  (new pollen only; otherwise −200) to
  +700 ms around detection. New records also have `currentTrace` samples
  [relative ms, shooter amps] exported as `traceMsAmps`. The first row saves available samples; a
  later revision adds recovery without overwriting newer labels. STOP can
  truncate recovery; abrupt power loss may lose the latest write. Earlier
  DIP, MANUAL and FEED_ONLY rows remain readable. No inferred samples.
  Only the scalar speed enters ShotCurve.
  Both mechanisms have optional ForwardIn/LeftIn pivots and CommandDeg in R.
  `wheel`, `source`, `outcome`, `note`, `upConfirmed`, `alliance`, `cell` identify context.
- `xIn,yIn,headingDeg` in field F; `pivotForwardIn,pivotLeftIn` in robot R;
  `rangeIn`, `requiredDeg,commandedDeg,trimDeg,aimErrorDeg` relative to robot forward.
- `targetRpm,measuredRpm,impactRpm` gearbox output (impact = event sample);
  `targetFps,measuredFps,modelFps,explorationFps,following` describe nominal
  surface command, observed surface speed, available baseline and applied
  experiment. `duty,kickerDuty` are commands, `volts,amps` supply and shooter
  current, `loopMs` sample period.
- New pollen shots store `preDipRpm/preDipFps` (last steady reading, paired
  with duty) and `steadyRpm/steadyFps` (mean 150–300 ms before detection).
  The latter requires at least three readings, all within 4% of target in
  that window, with no recent disable, target change, previous shot, invalid
  RPM or >100 ms gap. `measuredRpm/measuredFps` use this average for learning,
  otherwise the immediate reading. Missing averages are omitted. Old rows and
  nectar keep their original speeds. These are not measured ball velocities.
- `theoryFps` and the gray plot use the existing ideal projectile calculation:
  equal heights, 60°, no drag, 100% transfer; v = sqrt(g·range/sin(120°))
  in consistent units. It predicts **ball** speed, not encoder speed. Neither
  release geometry nor transfer efficiency has been validated. Do not use it
  to fill data gaps. Do not treat overlapping samples as independent trials
  for a polynomial fit.

## Host verification

From the repo root with Android Studio JBR, run
`./gradlew :TeamCode:assembleDebug` (Windows: `.\gradlew.bat`). As for
[MatchPoseCheck](COMPETITION.md), put the TeamCode debug javac classes,
RobotCore and Dashboard runtime jars, android.jar and Gson on a host classpath
`$checkCp` (semicolon-separated on Windows). With JBR bin on PATH:

```powershell
javac -cp $checkCp -d TeamCode/build/tmp TeamCode/src/test/java/org/firstinspires/ftc/teamcode/ShotLabCheck.java
java -ea -cp "TeamCode/build/tmp;$checkCp" org.firstinspires.ftc.teamcode.ShotLabCheck
javac -cp $checkCp -d TeamCode/build/tmp TeamCode/src/test/java/org/firstinspires/ftc/teamcode/training/ShotFeedCheck.java
java -ea -cp "TeamCode/build/tmp;$checkCp" org.firstinspires.ftc.teamcode.training.ShotFeedCheck
javac -cp $checkCp -d TeamCode/build/tmp TeamCode/src/test/java/org/firstinspires/ftc/teamcode/training/DetectorReplay.java
java -cp "$checkCp;TeamCode/build/tmp" org.firstinspires.ftc.teamcode.training.DetectorReplay ../output/shot-lab/detector-1798498583498-1818948325.csv POLLEN:49427 POLLEN:52492 POLLEN:55794 POLLEN:61801 POLLEN:65015
```

The last command needs the local five-ball recording (not shipped with the app).
It replays both wheels using sample timestamps, not kicker commands or old decisions.
Expected events are wheel:elapsedMs in order, within 100 ms of each observed
dip, with no extras. Omit the events for a report on a different detector CSV.

This exercises synthetic detection, geometry, edits, replay, gaps, misses,
bands, bounds and export. Inspect `TeamCode/build/tmp/shot-lab-synthetic.html`;
never use that fixture as field data. Verify real dip thresholds, false
positives, session reload, both wheel ratios, manual fallback and STOP on
hardware before adopting competition settings. Also check Hub port access,
connect/reconnect, field headings, loop timing and journal size under a live feed.
The desktop browser test exercises a temporary file-backed test server,
not Android networking, OpMode scheduling or real sensor data.
