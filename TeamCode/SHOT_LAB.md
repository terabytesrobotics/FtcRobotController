# Shot Lab | driver + spotter

The driver chooses where to shoot and how fast. The spotter owns the evidence.
A miss is just as important to record as a make. Start with an empty log; no
scripted route, automatic feeding, laptop connection or prior fit is required.

## First session

1. Use **Calibration → Shot Lab**. Start at a measured corner or any known pose.
   In INIT, gamepad 1 D-pad left selects RED, right BLUE. Check live Pinpoint.
   To seed it while stationary, enter `RED,xIn,yIn,headingDeg` (or BLUE, replacing
   placeholders with measured numbers) in Dashboard → MatchPose →
   REFERENCE_ALLIANCE_X_IN_Y_IN_DEG and tap Y. Verify the readback. Use robot
   center, +X toward audience, +Y toward blue, positive CCW from +X. Practice
   does not save match checkpoints; a reference write **does** change Pinpoint.
2. Validate the actual mechanism, guarding, rated speed, travel, aiming sign,
   clear range and stop controls before running. Do not energize an unguarded
   or unrated launcher. Software RPM caps are not mechanical ratings. No
   speed-ready, tilt or alignment interlock: the driver decides when to feed.
3. Start. Check the indicated alliance CELL is visibly up and aim is reachable;
   turn the chassis if necessary. Confirm up with Y. Start with stationary
   single attempts: spin up, wait for stable measured speed, briefly feed one
   piece, release, let it recover. Confirm one new record per actual shot.
   The spotter can work live on gamepad 2 or the driver can pause to review.
4. Repeat at several nearby speeds (including ones that miss), then change
   distance, side and angle. Try both mechanisms separately. Recheck UP after
   every tip; toggle it off when unsure. Use actual speed groups on the display
   to plan the next samples. Revisit the edges and test on a different battery.
   Repeated shots from one spot are not independent validation.
5. Follow is optional. The range summary updates even in manual. As labels
   accumulate, try the baseline and small deviations either side. Recheck
   the active speed **before each feed**: changing range, editing a label or
   losing support can immediately switch between baseline and manual.

## Browser spotter

1. On a trusted practice network, INIT **Shot Lab**. Join the Hub Wi-Fi on
   the spotter device, open `http://<Hub-IP>:8181/` (e.g.
   `http://192.168.43.1:8181/` if that is your Hub address) and enter the
   six digits in **Shot Spotter** telemetry. Use a current Chrome browser.
   INIT allows history review; LIVE means the driver started the OpMode.
   The server stops with Shot Lab; a new INIT generates a new PIN.
   If port binding fails, use the gamepad. No Internet service required.
2. Watch the shot first. Match number, wheel, time and distance. Check
   **Cell was up** only if true. Choose **Made** or **Missed** (optional
   directional detail, then Done). **Skip** records an unknown result;
   **Invalid shot** records a wrong/down CELL, transition, jam or false
   trigger. Neither contributes to the band. The next waiting item appears
   after confirmation. New arrivals don't select themselves over a review.
3. Undo the last action or open History, select an entry, change its
   observation or UP flag, then save. A/B/X shortcuts work on the live
   feed, not in history. Use one spotter where possible. Conflicting label
   revisions are rejected. After a lost response check History before retrying;
   no edits are queued offline. Old unlabeled rows also appear as waiting.
4. Learning uses the same ShotCurve as the OpMode. Select the wheel and
   expand uncertainty for counts and intervals. Export CSV downloads the
   latest entries including available trace arrays, not a model or a journal
   import. For practice without a robot use [the local driver](../tools/spotter-demo/README.md).

Shot Lab owns SpotterServer and the same ShotLog used by the gamepads.
Browsers poll every 500 ms; unchanged versions return no body. Changes send
the full snapshot including traces. Test latency and memory on large journals.
POST /label accepts only a known ID, prior edit timestamp and review fields,
not arbitrary samples, motor commands or files. The PIN and session check
are not encryption: use only trusted peers. An accepted correction can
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
settings. These are hypotheses. **Robot range and aim still use HiveAim**
(|X| 20, |Y| 13.25 in); the estimated mouth center for the visual comparison
and practice is different (|X| ~15.77, |Y| 12.75). Do not interpret an offset
as proof of a targeting error. Neither overlay nor prediction affects the fit.

## Suggested test (advisory only)

In DRIVE, choose the wheel, verify the CELL for your side is actually raised,
confirm with Y and zero the trim with B. The browser Feed shows a proposed
robot-center X/Y in field inches, field heading in degrees, horizontal pivot
range and wheel surface ft/s. Check the pose readback, physical clearance,
guarding, validated speeds and UP state yourself. Use manual mode and the
normal driver controls if you want to try it. **No automatic driving, speed
change, firing, tilt sensing or interlock.** Y is a driver assertion; clear
it when the HIVE tips. REVIEW, no pose, no UP confirmation or nonzero trim
withholds advice. Changing side clears UP. The browser summarizes the next
test under a pending shot so the operator can keep labeling the current one.

The feed recomputes advice on journal or driver-context changes, not on
every inch of driving. It uses ShotCurve's current eligible records, pooled
across positions per wheel. It never inserts a proposed shot. The actual
ShotRecorder event, measured pre-dip speed and subsequent label determine
what counts, even if you ignore the suggestion. The purple prediction,
practice cue and miss direction do not decide success. Only the **existing**
Follow feature uses an empirical band to set speed; suggestions never do.

How ShotAdvisor ranks a finite set of center-aim experiments:

- Cold start: use range groups from 30 through 66 in, trying 42 first.
  Try four 2 ft/s groups at or just below the configured initial wheel speed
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
  and fewer trials in the measured range/speed group. Reward untested ranges,
  promising but unsupported groups and neighbors of a supported speed.
  Discount already supported ranges, established speeds and consistently
  poor groups. The displayed interval is for the group's make probability,
  not confidence in a new position or in the suggested test. Nearby counts
  describe coverage, not an XY-dependent fit. The weights are heuristics,
  not a global optimum. Repeats can be more useful than new positions.
- Pending events reserve the same wheel's measured group and nearby positions
  within 8 in where known. Review the queue if all options are reserved.
  Skips and invalids release reservations without counting. Corrections and
  Undo recompute from the latest rows. The same proposal can return.

### Train locally, share evidence

On the robot select alliance in INIT, drive on the desired X side and
confirm the raised CELL with Y. This constrains advice, not recording or
driving. A side change clears UP; do not confirm a down or moving target.
The desktop Area selector changes future suggestions without resetting
the practice journal. Real and practice logs are never combined.

The speed fit has one set of groups per wheel, not four. Each eligible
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
speed may still reserve their group. A reflected direction would transform
as atan2(sy sin h, sx cos h); a single reflection reverses yaw handedness.
Advice instead constructs a physical target ray and applies the actual
robot pivot offsets in F. No 90° field rotation is assumed.

This assumes repeatable symmetric targets *within each mode*. The robot
and desktop target estimates differ as noted above. Verify UP state, pivot
offsets, field clearances, servo travel, wheel calibration and equivalent
shots on each physical CELL; obstructions, spin and left/right mechanism
bias may break symmetry. Inspect the original observations by area before
trusting shared settings. The heuristic neither certifies routes nor learns
that every point in a range group is equally good.

## Controls

| Gamepad 1 in DRIVE | Action |
|---|---|
| Left stick, right stick X | Robot-relative translate, yaw |
| X while stopped spinning | Switch pollen / nectar; resets trim, offset and UP |
| RB / RT | Toggle selected wheel / hold to feed its kicker while enabled |
| LT | Proportional center collector |
| Y | Toggle current CELL visibly UP. Resets on side change, lost pose or review. This is a label, not an interlock. |
| A | Toggle manual (default) / Follow. Resets speed offset. |
| D-pad up/down | Manual or no usable prediction: +/−25 pollen or 10 nectar gearbox RPM (~0.41 ft/s). With a learned speed: +/−0.5 ft/s offset, limited to ±5. |
| D-pad left/right | +1° CCW / −1° trim. Final turret travel stays within ±15°. |
| B | Zero speed offset and aim trim |
| LB | Mark a shot manually while spinning if the detector misses it. Check for duplicates. |
| Right stick click (R3) | Enter/leave REVIEW: stop drive, collector, spin and feed. Release triggers and center sticks before resuming. |

**Spotter: gamepad 2 live, or gamepad 1 in REVIEW.** The arrow identifies
the selected record in a five-row window. Selection stays put as shots arrive.
RB jumps to latest; up/down selects older/newer. Verify the number and wheel.

- A = made, B = missed, X = unknown/skip. Re-select and change anytime.
- Left/right cycle the independent observation: unknown, short, long, off-axis,
  high/low, left/right, side, bounced out, settled, jam, false trigger,
  wrong cell, tipping or other. For example, B plus
  UNKNOWN is a definite miss with unknown direction. X is an unknown outcome.
  Short/long describe what happened, **not** why. Use X + FALSE_TRIGGER for
  duplicates. Y corrects the selected record's UP flag only.
- Each change saves immediately and refits on the Hub. Use LB in REVIEW to
  export a fresh report after corrections. Wait for the export message.

## What counts as evidence

- **DIP:** each enabled wheel independently looks for a one-sample drop of at
  least 6% of target after reaching 96%, during feed or within 300 ms after.
  Re-arm after recovery; 250 ms minimum separation. Changed target, gaps over
  150 ms and invalid samples disarm. Use pre-drop speed and duty with detection
  pose/time. **FEED_ONLY** preserves the start of a feed with no detected dip
  after release or at Stop; **MANUAL** uses the button instant. Neither is a
  measured exit. Review all sources. One long feed can hide several shots;
  a jam or encoder noise can mimic one. Validate against a human count before
  relying on this. No beam break or ball-speed sensor.
- **Distance:** horizontal inches from each pivot to the existing HiveAim
  target, not robot-center or 3D slant range. Robot center X selects side;
  alliance selects Y. Pivot offsets and target geometry are provisional. Aim
  error is commanded (after travel limit) minus nominal bearing, not measured
  servo position. Check signs and offsets on the actual robot.
- **Fit:** separate wheels, nearest 6 in range and 2 ft/s measured speed
  (halfway rounds up). All located attempts enter range counts. For speed
  statistics require a known outcome, confirmed UP, positive finite range and
  speed, absolute aim error ≤3°, measured speed within 5% of command, and
  no jam, false trigger, wrong CELL or tipping flag. Other observations stay in the log.
  A qualifying miss counts against that group, never as a target or a
  directional speed correction. The model pools positions, sides and motion;
  inspect XY, heading, trim, supply voltage and observations for differences.
- **Support:** show makes/trials and a 95% Wilson interval for the make
  probability. Require ≥5 trials, ≥75% made and lower bound >50%. Thus 5/5
  qualifies but 4/5 doesn't. Require at least two adjacent supported speed
  groups. Separate runs stay separate. Endpoints are median successful
  measured speeds of the first and last groups; width is their difference.
  This is observed support, not a guarantee between samples, true outer
  limits, or a confidence interval on width. Sparse ranges stay unsupported.
- **Baseline:** median successful speed in the middle group of the longest
  supported run (lower for ties and even medians). No interpolation across
  range groups or extrapolation. A bin boundary can cause a step. Treat these
  thresholds as initial team choices, not a field-validated accuracy claim.
- **Competition:** RED/BLUE TELEOP and AUTO load the journal at INIT.
  Robot.aimAtAllianceHive selects a speed for each wheel independently with
  zero exploration. Stationary Autos still don't aim or fire. Missing or
  unreadable data, missing pose, unsupported range, aim error >3° or invalid
  RPM uses the existing manual target. D-pad still adjusts that fallback.
  The learned target replaces only the desired speed, not the previous RPM
  → duty calibration or feedback. Pollen uses 10:10 and nectar 20:8 with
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
  `trace` contains [relative ms, encoder surface ft/s] samples from −200 to
  +700 ms around DIP or MANUAL. The first row saves available samples; a
  later revision adds recovery without overwriting newer labels. STOP can
  truncate recovery; abrupt power loss may lose the latest write. FEED_ONLY
  has no trace. No inferred samples. Only the scalar speed enters ShotCurve.
  Both mechanisms have optional ForwardIn/LeftIn pivots and CommandDeg in R.
  `wheel`, `source`, `outcome`, `note`, `upConfirmed`, `alliance`, `cell` identify context.
- `xIn,yIn,headingDeg` in field F; `pivotForwardIn,pivotLeftIn` in robot R;
  `rangeIn`, `requiredDeg,commandedDeg,trimDeg,aimErrorDeg` relative to robot forward.
- `targetRpm,measuredRpm,impactRpm` gearbox output (impact = event sample);
  `targetFps,measuredFps,modelFps,explorationFps,following` describe nominal
  surface command, observed surface speed, available baseline and applied
  experiment. `duty,kickerDuty` are commands, `volts,amps` supply and shooter
  current, `loopMs` sample period.
- `theoryFps` and the gray plot use the existing ideal projectile calculation:
  equal heights, 60°, no drag, 100% transfer; v = sqrt(g·range/sin(120°))
  in consistent units. It predicts **ball** speed, not encoder speed. Neither
  release geometry nor transfer efficiency has been validated. Do not use it
  to fill data gaps. At six supported ranges the report compares linear and
  quadratic fits to the working targets by leave-one-range-out mean absolute
  error. Draw quadratic only with >10% improvement over a nontrivial linear
  error (>0.01 ft/s). Neither fitted curve commands the robot.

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
```

This exercises synthetic detection, geometry, edits, replay, gaps, misses,
bands, bounds and export. Inspect `TeamCode/build/tmp/shot-lab-synthetic.html`;
never use that fixture as field data. Verify real dip thresholds, false
positives, session reload, both wheel ratios, manual fallback and STOP on
hardware before adopting competition settings. Also check Hub port access,
pair/re-pair, field headings, loop timing and journal size under a live feed.
The desktop browser test exercises a temporary file-backed test server,
not Android networking, OpMode scheduling or real sensor data.
