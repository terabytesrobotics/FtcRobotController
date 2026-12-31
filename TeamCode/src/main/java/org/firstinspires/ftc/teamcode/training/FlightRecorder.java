package org.firstinspires.ftc.teamcode.training;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.CellGate;
import org.firstinspires.ftc.teamcode.ShotTheory;
import org.firstinspires.ftc.teamcode.WallStart;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.locks.LockSupport;

// One control-loop producer, one file writer. Neither waits for the other.
public final class FlightRecorder {
    private static final int CAPACITY = 128, MAX_ROWS = 100_000;
    private static final long SAMPLE_NS = 50_000_000L, SYNC_NS = 250_000_000L;
    private static final String HEADER = "unixMs,elapsedMs,loopMs,phase,reason,alliance,wheel,pinpoint,"
            + "xIn,yIn,headingDeg,podXticks,podYticks,targetXIn,targetYIn,targetDeg,dxIn,dyIn,dHeadingDeg,"
            + "forward,left,ccw,frontLeft,frontRight,backLeft,backRight,volts,voltageAgeMs,lb,spotter,dropped";
    private static final String DETECTOR_HEADER = "unixMs,elapsedMs,sampleMs,loopMs,wheel,enabled,targetRpm,rpm,"
            + "amps,duty,kickerDuty,armedBefore,baselineRpm,baselineAmps,baselineAgeMs,"
            + "dropPctTarget,riseAmps,dipSeen,riseSeen,decision,hit,dropped";
    private final boolean detectorLog;
    private final String matchMode, runId;
    private static final String MATCH_COLUMNS = ",opMode,runId,alliance,pinpoint,xIn,yIn,headingDeg,volts,"
            + "collectorDuty,forward,left,ccw,frontLeft,frontRight,backLeft,backRight,"
            + "videoMs,rangeIn,turretCommandDeg,nectarKickerDuty,intakeVideoMs,intakeReadMs,"
            + "collectorTicksPerSec,collectorAmps,nectarKickerTicksPerSec,nectarKickerAmps"
            + ",controlState,feedGate,speedMode,theoryBlock,trimFps,inTravel,cellGate,cellUp,pipeline,"
            + "cameraAgeMs,visibleTags,matchingTags,stableFrames,tagMinZIn,tagMaxZIn,tagForwardIn,tagAbsRightIn";
    private String controlState = "", feedGate = "";
    private CellGate cell;
    private ShotTheory pollenModel, nectarModel;
    private long videoStartMs;
    private double pollenRange, nectarRange;
    private Double pollenYaw, nectarYaw;
    private final String baseName;
    private String matchAlliance, matchSensor;
    private Pose2D matchPose;
    private double matchVolts;
    private DriveSignal matchDrive;
    private WheelPowers matchPowers;
    private double matchCollector;
    private double nectarKickerDuty, intakeReadMs, collectorTicks, collectorAmps, nectarTicks, nectarAmps;
    private long intakeVideoMs;
    private final long origin = System.nanoTime();
    private final Row[] ring = new Row[CAPACITY];
    private final Thread writer;
    private volatile int published, consumed;
    private volatile boolean closing;
    private volatile String status = "Opening CSV";
    private int dropped;
    private long nextSample, nextVoltage;
    private String previousPhase = "", previousReason = "", previousSensor = "";

    public FlightRecorder(File directory) {
        this(directory, false);
    }

    public static FlightRecorder detectorLog(File directory) {
        return new FlightRecorder(directory, true);
    }

    private FlightRecorder(File directory, boolean detectorLog) {
        this(directory, detectorLog, null, null, null);
    }

    FlightRecorder(File directory, boolean detectorLog, String mode, String run, String baseName) {
        this.detectorLog = detectorLog;
        this.baseName = baseName;
        matchMode = mode;
        runId = run;
        for (int i = 0; i < ring.length; i++) ring[i] = new Row();
        writer = new Thread(() -> write(directory), "ShotLab-CSV");
        writer.setDaemon(true);
        writer.setPriority(Thread.MIN_PRIORITY);
        writer.start();
    }

    boolean isMatch() { return matchMode != null; }

    void gates(String state, String feed, CellGate gate) {
        controlState = state;
        feedGate = feed;
        cell = gate;
    }

    void models(ShotTheory pollen, ShotTheory nectar) {
        pollenModel = pollen;
        nectarModel = nectar;
    }

    public String status() {
        return dropped == 0 ? status : status + " | dropped " + dropped;
    }

    public void close() { closing = true; }

    // Producer thread only. The file writer sees copied values, never robot hardware.
    void matchContext(String alliance, String sensor, Pose2D pose, double volts,
                      DriveSignal drive, WheelPowers powers, double collectorDuty, long startMs) {
        videoStartMs = startMs;
        matchAlliance = alliance;
        matchSensor = sensor;
        matchPose = pose;
        matchVolts = volts;
        matchDrive = drive;
        matchPowers = powers;
        matchCollector = collectorDuty;
    }

    void aim(double pollenIn, double nectarIn, Double pollenDeg, Double nectarDeg) {
        pollenRange = pollenIn;
        nectarRange = nectarIn;
        pollenYaw = pollenDeg;
        nectarYaw = nectarDeg;
    }

    void intake(double duty, long videoMs, double readMs, double centerSpeed, double centerCurrent,
                double kickerSpeed, double kickerCurrent) {
        nectarKickerDuty = duty;
        intakeVideoMs = videoMs;
        intakeReadMs = readMs;
        collectorTicks = centerSpeed;
        collectorAmps = centerCurrent;
        nectarTicks = kickerSpeed;
        nectarAmps = kickerCurrent;
    }

    // Only the writer touches storage, even on STOP. No queue lock, CSV formatting or I/O on offer.
    Row reserve(long now, String phase, String reason, String sensor) {
        if (closing) return null;
        boolean change = !phase.equals(previousPhase) || !reason.equals(previousReason)
                || !sensor.equals(previousSensor);
        if (!change && now < nextSample) return null;
        nextSample = now + SAMPLE_NS;
        Row row = nextRow(now);
        if (row == null) return null;
        row.phase = phase;
        row.reason = reason;
        row.sensor = sensor;
        row.urgent = change && ("ABORTED".equals(phase) || "STAGED".equals(phase)
                || "DEPART".equals(phase) || "DRIVE".equals(phase));
        return row;
    }

    private Row nextRow(long now) {
        if (closing) return null;
        if (published - consumed >= CAPACITY) {
            dropped++;
            return null;
        }
        Row row = ring[published % CAPACITY];
        row.unixMs = System.currentTimeMillis();
        row.elapsedMs = (now - origin) / 1_000_000;
        row.dropped = dropped;
        return row;
    }

    // No 20 Hz pose throttling: keep the exact detector inputs and pre-update baseline.
    void detectorSample(long ms, double loopMs, Shot.Wheel wheel, boolean enabled, double targetRpm,
                        double rpm, double amps, double duty, double kickerDuty, ShotDetector detector,
                        boolean hit) {
        Row row = nextRow(System.nanoTime());
        if (row == null) return;
        row.sampleMs = ms;
        row.loopMs = loopMs;
        row.wheel = wheel.name();
        row.enabled = enabled;
        row.targetRpm = targetRpm;
        row.rpm = rpm;
        row.amps = amps;
        row.duty = duty;
        row.kickerDuty = kickerDuty;
        row.armedBefore = detector.armedBefore;
        row.baselineRpm = detector.referenceRpm;
        row.baselineAmps = detector.referenceAmps;
        row.baselineAgeMs = detector.referenceAgeMs;
        row.dipSeen = detector.dipSeen;
        row.riseSeen = detector.riseSeen;
        row.reason = detector.decision;
        row.hit = hit;
        row.urgent = hit;
        if (matchMode != null) {
            row.videoMs = ms - videoStartMs;
            boolean pollen = wheel == Shot.Wheel.POLLEN;
            row.controlState = controlState;
            row.feedGate = feedGate;
            ShotTheory model = pollen ? pollenModel : nectarModel;
            row.speedMode = model == null ? "" : model.mode().name();
            row.theoryBlock = model == null || model.blockedReason() == null ? "" : model.blockedReason();
            row.trimFps = model == null ? Double.NaN : model.offsetFps();
            row.inTravel = model != null && model.inTravel();
            row.cellStatus = cell == null ? null : cell.status();
            if (cell != null) {
                row.cellUp = cell.open();
                row.pipeline = cell.pipeline();
                row.cameraAge = cell.ageMs();
                row.visible = cell.seen();
                row.matching = cell.count();
                row.frames = cell.frames();
                row.minZ = cell.minHeightIn();
                row.maxZ = cell.maxHeightIn();
                row.tagForward = cell.forwardIn();
                row.tagRight = cell.lateralIn();
            }
            row.range = matchPose == null ? Double.NaN : pollen ? pollenRange : nectarRange;
            Double angle = pollen ? pollenYaw : nectarYaw;
            row.yaw = angle == null ? Double.NaN : angle;
            row.alliance = matchAlliance;
            row.sensor = matchSensor;
            row.x = matchPose == null ? Double.NaN : matchPose.getX(DistanceUnit.INCH);
            row.y = matchPose == null ? Double.NaN : matchPose.getY(DistanceUnit.INCH);
            row.heading = matchPose == null ? Double.NaN : matchPose.getHeading(AngleUnit.DEGREES);
            row.volts = matchVolts;
            row.collectorDuty = matchCollector;
            row.nectarKickerDuty = nectarKickerDuty;
            row.intakeVideoMs = intakeVideoMs;
            row.intakeReadMs = intakeReadMs;
            row.collectorTicks = collectorTicks;
            row.collectorAmps = collectorAmps;
            row.nectarTicks = nectarTicks;
            row.nectarAmps = nectarAmps;
            row.drive = matchDrive;
            row.powers = matchPowers;
        }
        published++;
    }

    void publish(Row row) {
        previousPhase = row.phase;
        previousReason = row.reason;
        previousSensor = row.sensor;
        published++;
    }

    public void sample(Robot robot, ShotRun run, WallStart wall, Shot.Wheel wheel,
                       String event, boolean fresh, boolean lb, boolean spotter, WheelPowers powers) {
        if (closing) return;
        try {
            long now = System.nanoTime();
            String phase = event != null ? event : run.phase().name();
            Row row = reserve(now, phase, run == null ? "" : run.status(), robot.pinpointStatus());
            if (row == null) return;
            row.alliance = robot.alliance.name();
            row.wheel = wheel.name();
            row.loopMs = fresh ? robot.updateDTSeconds * 1000 : Double.NaN;
            row.hasPose = fresh && robot.hasFieldPose();
            if (row.hasPose) {
                row.x = robot.getPos().getX(DistanceUnit.INCH);
                row.y = robot.getPos().getY(DistanceUnit.INCH);
                row.heading = robot.getHeadingDeg();
                row.podX = robot.podXTicks();
                row.podY = robot.podYTicks();
            } else row.x = row.y = row.heading = Double.NaN;

            ShotAdvisor.Advice plan = run == null ? null : run.plan();
            if (plan != null) {
                row.tx = plan.xIn;
                row.ty = plan.yIn;
                row.th = plan.headingDeg;
            } else if (wall != null && (run == null || run.staging())) {
                row.tx = run == null ? wall.xIn : wall.stageXIn;
                row.ty = wall.yIn;
                row.th = wall.headingDeg;
            } else row.tx = row.ty = row.th = Double.NaN;

            // Lynx voltage requires a bus transaction. Never add one during motion, spin or feed.
            if (fresh && now >= nextVoltage && (run == null || !run.active())) {
                nextVoltage = now + 1_000_000_000L;
                try { robot.batteryVolts(); } catch (RuntimeException ignored) { /* retain last sample age */ }
            }
            row.volts = robot.lastBatteryVolts();
            row.ageMs = Double.isFinite(row.volts) ? (System.nanoTime() - robot.voltageNanos()) / 1_000_000 : -1;
            row.drive = run != null && run.active() && event == null ? run.drive() : DriveSignal.ZERO;
            row.powers = powers;
            row.lb = lb;
            row.spotter = spotter;
            publish(row);
        } catch (RuntimeException failure) {
            status = "CSV sample failed: " + failure;
            close();
        }
    }

    private void write(File directory) {
        try {
            if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory())
                throw new IOException("Cannot create log directory");
            String prefix = matchMode != null ? matchMode + "-" : detectorLog ? "detector-" : "auto-";
            File file = baseName == null ? File.createTempFile(prefix + System.currentTimeMillis() + "-", ".csv", directory)
                    : new File(directory, baseName + ".csv");
            if (baseName != null && !file.createNewFile()) throw new IOException("CSV already exists");
            try (FileOutputStream stream = new FileOutputStream(file);
                 BufferedWriter out = new BufferedWriter(new OutputStreamWriter(stream, StandardCharsets.UTF_8))) {
                out.write(detectorLog ? DETECTOR_HEADER : HEADER);
                if (matchMode != null) out.write(MATCH_COLUMNS);
                out.write('\n');
                out.flush();
                stream.getFD().sync();
                if (!closing) status = file.getName();
                long lastSync = System.nanoTime();
                boolean dirty = false;
                while (true) {
                    boolean ending = closing;
                    int end = published;
                    boolean urgent = false;
                    while (consumed < end) {
                        Row row = ring[consumed % CAPACITY];
                        out.write(detectorLog ? row.detectorCsv() : row.csv());
                        if (matchMode != null) out.write(row.matchCsv(matchMode, runId));
                        out.write('\n');
                        urgent |= row.urgent;
                        consumed++;
                        dirty = true;
                        if (consumed == MAX_ROWS) {
                            status = "CSV row limit reached";
                            closing = true;
                            ending = true;
                            break;
                        }
                    }
                    if (dirty && (ending || urgent || System.nanoTime() - lastSync >= SYNC_NS)) {
                        out.flush();
                        stream.getFD().sync();
                        lastSync = System.nanoTime();
                        dirty = false;
                    }
                    if (ending) break;
                    LockSupport.parkNanos(20_000_000L);
                }
            }
        } catch (IOException | RuntimeException failure) {
            status = "CSV unavailable: " + failure;
            closing = true;
        }
    }

    static final class Row {
        long unixMs, elapsedMs, ageMs;
        String phase, reason, sensor, alliance, wheel;
        double loopMs, x, y, heading, tx, ty, th, volts;
        int podX, podY, dropped;
        boolean hasPose, lb, spotter, urgent;
        DriveSignal drive;
        WheelPowers powers;
        long sampleMs, baselineAgeMs;
        long videoMs;
        long intakeVideoMs;
        double nectarKickerDuty, intakeReadMs, collectorTicks, collectorAmps, nectarTicks, nectarAmps;
        double range, yaw;
        double targetRpm, rpm, amps, duty, kickerDuty, baselineRpm, baselineAmps, collectorDuty;
        boolean enabled, armedBefore, dipSeen, riseSeen, hit;
        String controlState, feedGate, speedMode, theoryBlock, cellStatus;
        boolean inTravel, cellUp;
        int pipeline, visible, matching, frames;
        long cameraAge;
        double trimFps, minZ, maxZ, tagForward, tagRight;

        String detectorCsv() {
            double drop = targetRpm > 0 ? 100 * (baselineRpm - rpm) / targetRpm : Double.NaN;
            return unixMs + "," + elapsedMs + "," + sampleMs + "," + loopMs + "," + wheel + "," + enabled
                    + "," + targetRpm + "," + rpm + "," + amps + "," + duty + "," + kickerDuty
                    + "," + armedBefore + "," + baselineRpm + "," + baselineAmps + "," + baselineAgeMs
                    + "," + drop + "," + (amps - baselineAmps) + "," + dipSeen + "," + riseSeen
                    + "," + reason + "," + hit + "," + dropped;
        }

        private static String quote(String s) {
            return "\"" + s.replace("\"", "\"\"").replace('\n',' ').replace('\r',' ') + "\"";
        }

        String matchCsv(String mode, String run) {
            return "," + mode + "," + run + "," + alliance + "," + quote(sensor)
                    + "," + x + "," + y + "," + heading + "," + volts + "," + collectorDuty
                    + "," + drive.getForward() + "," + drive.getLeft() + "," + drive.getCounterclockwise()
                    + "," + powers.getFrontLeft() + "," + powers.getFrontRight()
                    + "," + powers.getBackLeft() + "," + powers.getBackRight()
                    + "," + videoMs + "," + range + "," + yaw
                    + "," + nectarKickerDuty + "," + intakeVideoMs + "," + intakeReadMs
                    + "," + collectorTicks + "," + collectorAmps + "," + nectarTicks + "," + nectarAmps
                    + "," + quote(controlState) + "," + quote(feedGate) + "," + speedMode + "," + quote(theoryBlock)
                    + "," + trimFps + "," + inTravel
                    + (cellStatus == null ? ",n/a,n/a,-1,-1,-1,-1,-1,NaN,NaN,NaN,NaN"
                    : "," + quote(cellStatus) + "," + cellUp + "," + pipeline + "," + cameraAge + "," + visible
                    + "," + matching + "," + frames + "," + minZ + "," + maxZ + "," + tagForward + "," + tagRight);
        }

        String csv() {
            return unixMs + "," + elapsedMs + "," + loopMs + "," + phase + "," + quote(reason)
                    + "," + alliance + "," + wheel + "," + quote(sensor) + "," + x + "," + y + "," + heading
                    + "," + (hasPose ? podX + "," + podY : ",") + "," + tx + "," + ty + "," + th
                    + "," + (tx-x) + "," + (ty-y) + "," + Math.IEEEremainder(th-heading, 360)
                    + "," + drive.getForward() + "," + drive.getLeft() + "," + drive.getCounterclockwise()
                    + "," + powers.getFrontLeft() + "," + powers.getFrontRight()
                    + "," + powers.getBackLeft() + "," + powers.getBackRight()
                    + "," + volts + "," + ageMs + "," + lb + "," + spotter + "," + dropped;
        }
    }
}
