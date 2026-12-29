# Shot Spotter | practice driver

Double-click **Spotter.cmd** on Windows in this checkout. Keep the console open.
Requires Android Studio's JBR or JAVA_HOME (JDK 21), an existing Gradle 8.13
cache with RobotCore 12.0.0 and Gson 2.11.0, and a modern browser. No installs.
The launcher opens a random loopback port and prints the URL; close the console
to discard practice. A browser reload alone does not clear the driver's memory.
Each launch uses a separate GUID-named class directory under ignored build/
and its own port and journal. Keep the URL for the session you want; opening
the launcher again does not resume or replace it. Windows PowerShell supplies
the GUID. Start only one browser test suite at a time (fixed fixture ports).

This is [Shot Lab's app](../../TeamCode/src/main/assets/spotter), including its
HTTP server, ShotLog, detector and ShotCurve. Only this desktop launcher adds
the practice endpoint and adaptive driver. It uses a fileless journal. No
robot connection, import, replication or model write. For robot setup see
[Shot Lab](../../TeamCode/SHOT_LAB.md).

1. Select an **Area** (default RED Audience). Start empty with **Try suggestion**, label the new shot, then see what
   to try next. Alternatively choose **Starter set** first. Nine made
   shots are already labeled. Mark #10 Made and check Learning. Correct #10
   to Missed via History to see support disappear. Undo restores the label.
2. Use **Auto feed** for an immediate shot and another every four seconds.
   Pause to catch up. The active shot stays put. Read the practice cue as
   the spotter's view, not the purple prediction. A/B/X = made/miss/skip.
   No speed or pose setup. Changing area pauses auto feed and retains the
   current review, queue and shared per-wheel evidence. Practice cues never
   submit a label. Live Shot Lab uses driver alliance and confirmed side instead.
3. **Learning → Export CSV** downloads both wheels and all depths, including
   per-shot outcome, pose, predictions and available time/speed arrays.
   It is not a Hub journal. The synthetic driver invents the 20 ms samples;
   ShotDetector uses proportional ft/s instead of RPM and a synthetic current
   pulse, not a measured motor load. Practice
   creates events by request, not by discovering unknown physical shots.

## How shots vary

The desktop driver uses [the same adviser as Shot Lab](../../TeamCode/SHOT_LAB.md#suggested-test-advisory-only).
It enacts the displayed wheel, alliance, side, center-aim pose and target
speed, rejecting stale practice requests. It recomputes range from that
pivot. Unlike live driving it assumes exact placement. The release assumptions, pre-dip
error, load and recovery vary too. Cues include blocked views, invalid
attempts and misses; their odds depend loosely on aim and speed error,
not the crossing visualization. This is not a ball-physics or accuracy model.

The optional Starter set deliberately concentrates on one random wheel,
the selected area, near 42 inches and two test speeds (40 and 42 ft/s). Poses and measured speeds
still vary. Only this shortcut prelabels the first nine records.

## Host test

With Node, installed Chrome and Playwright available, run `.\Spotter.cmd test`
here (set PLAYWRIGHT_PATH to an existing playwright module if needed).
PracticeCheck tests the adaptive loop, 50 starter sets and a separate
5,000-shot randomized detector/geometry stress sample (not the live driver).
The browser test uses two loopback ports, 18181 and 18182. The second driver writes
a disposable test journal in build/ and exercises the PIN-free, non-practice
HTTP routes. The TEST FIXTURE banner means no sensors were involved.
Screenshots in build/ are taken at 1024 × 640.

## Reviewing a shot

Tap Made or Missed once for the final outcome. Skip and Invalid exclude
unobserved or invalid attempts from learning; neither counts as a miss.
Each shot keeps its own pose and sample list. The browser recomputes the
prediction from that entry, not the next shot. Invalid or
unconfirmed entries have no prediction.

- **Field:** audience at bottom (+X down, +Y right), shaded target quadrant,
  ring at aim point. Arrow headings are field degrees, CCW from +X. Navy = body,
  gold = pollen, blue = nectar. The release is the active pivot. Bot yaw is
  relative to the aimed shot, sometimes beyond turret travel. Back out the robot center from
  this yaw and the assumed +4 in pollen or −4 in nectar forward offset. Aim
  each turret at the same target from its own pivot with ±15° travel. Markers
  are schematic, not scaled footprints. Other obstacles aren't modeled.
- **Wheel:** simulated speed, detection, dip and recovery from −200 to +700 ms.
- **Prediction:** violet dashed path and dot show the horizontal projection
  ending at the incoming mouth-plane crossing, even outside the outline.
  Without an above-floor crossing, show hypothetical floor contact instead.
  The disk uses +Y right on both sides and up along the tilted opening; it
  zooms out for misses. This uses synthetic pre-dip wheel speed times the
  saved transfer factor. Predictions never determine labels, eligibility or fit weights.

## Geometry and scope

[Official TU14](https://ftc-resources.firstinspires.org/ftc/game/manual#page=69),
§9.6, figs 9-8 to 9-11; field view fig 9-2, setup fig 10-2;
[FIRST axes](https://ftc-docs.firstinspires.org/en/latest/game_specific_resources/field_coordinate_system/field-coordinate-system.html).
Figure dimensions are nominal. The demo does not replace HiveAim or a CAD survey.

- F in inches: +X audience, +Y blue, +Z up. Initially red UP is (+X,−Y),
  blue UP (−X,+Y). Tip flips X independently per hive, not Y. Only model the
  stable UP face. Made/Missed implies UP. Skip or mark invalid otherwise.
- Center means mid-height on the symmetry line, not area centroid. Z = mean
  of 53.5 and 65.6 = 59.55. XY uses the same team calibration as HiveAim:
  red audience (+20, −12) in, mirrored for the other sides. Treating this
  point as the middle of the tilted plane is an assumption, not a CAD measurement.
- Range = horizontal synthetic release to center, not slant range. Approach
  from outward toward field +Y. Only the separate stress test uses depth
  offsets. An experimental 3/6/9 in offset goes inward along the negative
  outward normal (±cos30,0,sin30) in an approximately 12 in deep CELL.
  No evidence that deeper is better. Separate by depth before the real
  per-wheel fit, pooling hive sides within depth. Counts compare eligible
  trials, not matched experiments. Approximate weighted Wilson intervals describe make probability,
  not band endpoints. See [robot model](../../TeamCode/SHOT_LAB.md).
- Opening: five straight edges, 20 in width, shoulders approximated at 7.61
  above bottom and peak at 14. Ignore corner radii, ribs, obstruction and
  contact. Compare a nominal ball disk (1.4/1.8 in radius) to those edges at
  the incoming center-plane crossing only. Not full sphere passage, depth,
  settling, or scoring. Across is +Y, up follows the sloped mouth.
- Ideal speed solves constant gravity to a specified point, not necessarily
  a reachable incoming entry. The dashed comparison uses fixed illustrative values;
  the per-shot prediction solves the tilted-plane crossing with inward velocity above
  the floor. Release height, elevation and ball/wheel transfer are randomized
  examples, not measurements. No drag, spin, moving robot or moving hive.
  Sampling ranges are illustrative, NOT safe operating limits. Neither the
  geometry nor the illustrative cues assign labels or support to the fit.
