package org.firstinspires.ftc.teamcode.training;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.HiveAim;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import java.io.IOException;
import java.util.ArrayDeque;

public final class ShotRecorder {
    private final ShotDetector detector = new ShotDetector();
    private final Shot.Wheel wheel;
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();
    private final ArrayDeque<Shot> pending = new ArrayDeque<>();
    private final ArrayDeque<Long> events = new ArrayDeque<>();
    private double previousRpm, previousDuty;
    private Shot feedStart;
    private boolean wasFeeding;
    private long released, lastRecord = -1000;

    public ShotRecorder(Shot.Wheel wheel) { this.wheel = wheel; }

    // A short feed with no visible dip still gets one reviewable, unconfirmed row.
    public Shot sample(Robot robot, double trimDeg, boolean up, boolean mark) {
        boolean pollen = wheel == Shot.Wheel.POLLEN;
        Turret turret = pollen ? robot.pollenTurret : robot.nectarTurret;
        double rpm = turret.measuredRPM();
        boolean feeding = robot.kickerDuty(pollen) > 0;
        long ms = System.nanoTime() / 1_000_000;
        observe(ms, turret.flywheelSurfaceFeetPerSecond(rpm));
        boolean hit = detector.sample(ms, turret.isEnabled(), feeding, turret.targetRPM(), rpm);
        Shot result = null;
        if (feeding && !wasFeeding) {
            if (feedStart != null) result = flush();
            feedStart = capture(robot, turret, trimDeg, up, "FEED_ONLY", rpm, turret.commandedDuty());
        }
        if ((hit || (mark && turret.isEnabled())) && ms - lastRecord >= 250 && result == null) {
            lastRecord = ms;
            feedStart = null;
            result = capture(robot, turret, trimDeg, up, hit ? "DIP" : "MANUAL",
                    hit ? previousRpm : rpm, hit ? previousDuty : turret.commandedDuty());
        }
        if (!feeding && wasFeeding) released = ms;
        if (result == null && !feeding && ms - released > ShotDetector.FEED_TAIL_MS) result = flush();
        wasFeeding = feeding;
        previousRpm = rpm;
        previousDuty = turret.commandedDuty();
        if (result != null && !"FEED_ONLY".equals(result.source)) beginTrace(result, ms);
        return result;
    }

    // Keep overlap between successive shots. Gaps are not interpolated.
    void observe(long ms, double fps) {
        if (Double.isFinite(fps)) recent.add(new double[]{ms,fps});
        long oldest = (events.isEmpty() ? ms : events.peek()) - 200;
        while (!recent.isEmpty() && (recent.peek()[0] < oldest || recent.size()>512)) recent.remove();
    }

    private double[][] window(long event) {
        java.util.List<double[]> samples = new java.util.ArrayList<>();
        for (double[] p : recent) {
            double dt=p[0]-event;
            if (dt>=-200 && dt<=700) samples.add(new double[]{dt,p[1]});
        }
        return samples.toArray(new double[0][]);
    }

    void beginTrace(Shot shot, long ms) {
        shot.trace = window(ms);
        events.add(ms);
        pending.add(shot);
    }

    public void finishTraces(ShotLog log, boolean stopping) throws IOException {
        long ms = System.nanoTime()/1_000_000;
        while (!events.isEmpty() && (stopping || ms-events.peek()>=700)) {
            long event=events.remove();
            log.finishTrace(pending.remove().id,window(event));
        }
    }

    public Shot flush() {
        Shot pending = feedStart;
        feedStart = null;
        return pending;
    }

    private Shot capture(Robot robot, Turret turret, double trim, boolean up, String source,
                         double rpm, double duty) {
        boolean pollen = wheel == Shot.Wheel.POLLEN;
        Shot s = Shot.create();
        s.timeMs = System.currentTimeMillis();
        s.wheel = wheel;
        s.source = source;
        s.alliance = robot.alliance.name();
        s.pollenCommandDeg = robot.pollenTurret.headingCommandOrNull();
        s.nectarCommandDeg = robot.nectarTurret.headingCommandOrNull();
        s.pollenForwardIn = finite(HiveAim.POLLEN_FORWARD_IN);
        s.pollenLeftIn = finite(HiveAim.POLLEN_LEFT_IN);
        s.nectarForwardIn = finite(HiveAim.NECTAR_FORWARD_IN);
        s.nectarLeftIn = finite(HiveAim.NECTAR_LEFT_IN);
        s.pivotForwardIn = pollen ? HiveAim.POLLEN_FORWARD_IN : HiveAim.NECTAR_FORWARD_IN;
        s.pivotLeftIn = pollen ? HiveAim.POLLEN_LEFT_IN : HiveAim.NECTAR_LEFT_IN;
        s.trimDeg = trim;
        s.commandedDeg = turret.getHeadingTargetDegrees();
        s.upConfirmed = up;
        if (robot.hasFieldPose()) {
            HiveAim aim = robot.hiveAim();
            s.cell = aim.side();
            s.xIn = robot.getPos().getX(DistanceUnit.INCH);
            s.yIn = robot.getPos().getY(DistanceUnit.INCH);
            s.headingDeg = robot.getHeadingDeg();
            s.rangeIn = finite(aim.rangeIn(pollen));
            s.requiredDeg = finite(pollen ? aim.pollenDegrees() : aim.nectarDegrees());
            if (s.requiredDeg != null)
                s.aimErrorDeg = AngleUnit.normalizeDegrees(s.commandedDeg - s.requiredDeg);
            if (s.rangeIn != null)
                s.theoryFps = finite(turret.getMMPerSecond(s.rangeIn * 25.4, 0) / 304.8);
        }
        s.targetRpm = turret.targetRPM();
        s.targetFps = turret.flywheelSurfaceFeetPerSecond(s.targetRpm);
        s.following = turret.usingLearnedSpeed();
        if (s.following) s.explorationFps = turret.explorationFps();
        s.measuredRpm = finite(rpm);
        s.measuredFps = finite(turret.flywheelSurfaceFeetPerSecond(rpm));
        s.impactRpm = finite(turret.measuredRPM());
        s.duty = duty;
        s.kickerDuty = robot.kickerDuty(pollen);
        s.volts = finite(robot.batteryVolts());
        s.amps = finite(turret.getShooterCurrentAmps());
        s.loopMs = robot.updateDTSeconds * 1000;
        return s;
    }

    private static Double finite(double value) { return Double.isFinite(value) ? value : null; }
}
