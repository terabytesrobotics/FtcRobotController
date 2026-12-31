package org.firstinspires.ftc.teamcode.training;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.HiveAim;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import java.io.IOException;
import java.util.ArrayDeque;

public final class ShotRecorder {
    private final ShotDetector detector;
    private final Shot.Wheel wheel;
    private final ArrayDeque<double[]> recent = new ArrayDeque<>();
    private final ArrayDeque<Shot> pending = new ArrayDeque<>();
    private final ArrayDeque<Long> events = new ArrayDeque<>();
    private double steadyDuty, amps = Double.NaN;
    private static final int EARLY_MS = 300, LATE_MS = 150;
    private long continuousSince = -1, previousMs = -1;
    private double previousTarget;
    private FlightRecorder diagnostics;

    public void setDiagnostics(FlightRecorder diagnostics) { this.diagnostics = diagnostics; }

    public double currentAmps() { return amps; }

    public ShotRecorder(Shot.Wheel wheel) {
        this(wheel, false);
    }

    public ShotRecorder(Shot.Wheel wheel, boolean allowOffSpeed) {
        this.wheel = wheel;
        detector = new ShotDetector(wheel, allowOffSpeed);
    }

    // Record coast-down with outputs already off; don't interpret braking as another shot.
    public boolean coast(Turret turret, ShotLog log) throws IOException {
        if (events.isEmpty()) return false;
        observe(System.nanoTime()/1_000_000, turret.flywheelSurfaceFeetPerSecond(turret.getShooterRPM()),
                turret.getShooterCurrentAmps());
        finishTraces(log, false);
        return !events.isEmpty();
    }

    public Shot sample(Robot robot, double trimDeg, boolean up) {
        boolean pollen = wheel == Shot.Wheel.POLLEN;
        Turret turret = pollen ? robot.pollenTurret : robot.nectarTurret;
        double rpm = turret.measuredRPM();
        long ms = System.nanoTime() / 1_000_000;
        boolean enabled = turret.isEnabled();
        double target = turret.targetRPM();
        double current = Double.NaN;
        if (enabled || !events.isEmpty()) {
            try {
                current = turret.getShooterCurrentAmps();
            } catch (RuntimeException unavailable) {
                // Keep RPM evidence even when the current channel is unavailable.
                if (diagnostics == null || !diagnostics.isMatch()) throw unavailable;
            }
        }
        double fps = turret.flywheelSurfaceFeetPerSecond(rpm);
        if (!detect(ms, robot.updateDTSeconds * 1000, enabled, target, rpm, fps, current,
                turret.commandedDuty(), robot.kickerDuty(pollen))) return null;
        Shot result = capture(robot, turret, trimDeg, up);
        if (diagnostics != null && diagnostics.isMatch()) result.sampleMs = ms;
        if (pollen) savePollenSpeeds(result, ms, turret.flywheelSurfaceFeetPerSecond(1));
        beginTrace(result, ms);
        return result;
    }

    boolean detect(long ms, double loopMs, boolean enabled, double target, double rpm, double fps,
                   double current, double duty, double kickerDuty) {
        amps = current;
        boolean pollen = wheel == Shot.Wheel.POLLEN;
        if (pollen) observePollen(ms, enabled, target, rpm, fps, amps);
        else observe(ms, fps, amps);
        boolean hit = detector.sample(ms, enabled, target, rpm, amps);
        if (diagnostics != null)
            diagnostics.detectorSample(ms, loopMs, wheel, enabled, target, rpm,
                    amps, duty, kickerDuty, detector, hit);
        if (!hit && detector.preDipMs() == ms) steadyDuty = duty;
        return hit;
    }

    // Keep overlap between successive shots. Gaps are not interpolated.
    void observe(long ms, double fps, double currentA) {
        recent.add(new double[]{ms, fps, currentA});
        long oldest = (events.isEmpty() ? ms : events.peek()) - (wheel == Shot.Wheel.POLLEN ? EARLY_MS : 200);
        while (!recent.isEmpty() && (recent.peek()[0] < oldest || recent.size()>512)) recent.remove();
    }

    void observePollen(long ms, boolean enabled, double target, double rpm, double fps, double amps) {
        if (!enabled || !Double.isFinite(rpm) || !Double.isFinite(target) || target <= 0)
            continuousSince = -1;
        else if (continuousSince < 0 || target != previousTarget || ms <= previousMs || ms - previousMs > 100)
            continuousSince = ms;
        previousTarget = target;
        previousMs = ms;
        observe(ms, fps, amps);
    }

    void savePollenSpeeds(Shot s, long ms, double fpsPerRpm) {
        s.preDipRpm = s.measuredRpm;
        s.preDipFps = s.measuredFps;
        long start = continuousSince;
        continuousSince = -1; // A rapid follow-up must not average across this shot.
        if ("RPM_DIP_OFF_SPEED".equals(s.source)) return;
        if (start < 0 || ms - start < EARLY_MS) return;
        double sum = 0;
        int count = 0;
        for (double[] sample : recent) {
            double age = ms - sample[0];
            if (age < LATE_MS || age > EARLY_MS) continue;
            double fps = sample[1];
            if (!Double.isFinite(fps) || Math.abs(fps - s.targetFps) > .04 * s.targetFps) return;
            sum += fps;
            count++;
        }
        if (count < 3) return;
        s.measuredFps = s.steadyFps = sum / count;
        s.measuredRpm = s.steadyRpm = s.steadyFps / fpsPerRpm;
    }

    private double[][] window(long event, int channel) {
        java.util.List<double[]> samples = new java.util.ArrayList<>();
        for (double[] p : recent) {
            double dt=p[0]-event;
            if (dt >= (wheel == Shot.Wheel.POLLEN ? -EARLY_MS : -200) && dt<=700 && Double.isFinite(p[channel]))
                samples.add(new double[]{dt,p[channel]});
        }
        return samples.toArray(new double[0][]);
    }

    void beginTrace(Shot shot, long ms) {
        shot.trace = window(ms, 1);
        shot.currentTrace = window(ms, 2);
        events.add(ms);
        pending.add(shot);
    }

    public void finishTraces(ShotLog log, boolean stopping) throws IOException {
        finishTraces(log::finishTrace, stopping);
    }

    interface TraceSink {
        void save(String id, double[][] speed, double[][] current) throws IOException;
    }

    void finishTraces(TraceSink sink, boolean stopping) throws IOException {
        long ms = System.nanoTime()/1_000_000;
        while (!events.isEmpty() && (stopping || ms-events.peek()>=700)) {
            long event=events.remove();
            sink.save(pending.remove().id, window(event, 1), window(event, 2));
        }
    }

    private Shot capture(Robot robot, Turret turret, double trim, boolean up) {
        boolean pollen = wheel == Shot.Wheel.POLLEN;
        Shot s = Shot.create();
        s.timeMs = System.currentTimeMillis();
        s.wheel = wheel;
        boolean offSpeed = "HIT_OFF_SPEED".equals(detector.decision);
        s.source = offSpeed ? "RPM_DIP_OFF_SPEED" : pollen ? "RPM_DIP" : "RPM_CURRENT";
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
            s.xIn = robot.getPos().getX(DistanceUnit.INCH);
            s.yIn = robot.getPos().getY(DistanceUnit.INCH);
            s.headingDeg = robot.getHeadingDeg();
        }
        if (robot.hasFieldPose() && (robot.currentAim() || diagnostics == null || !diagnostics.isMatch())) {
            HiveAim aim = robot.hiveAim();
            s.cell = aim.side();
            s.cellXIn = "Audience".equals(s.cell) ? HiveAim.CELL_X_IN : -HiveAim.CELL_X_IN;
            s.cellYIn = robot.alliance == Robot.Alliance.RED ? -HiveAim.CELL_Y_IN : HiveAim.CELL_Y_IN;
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
        s.measuredRpm = detector.preDipRpm();
        s.measuredFps = finite(turret.flywheelSurfaceFeetPerSecond(s.measuredRpm));
        s.impactRpm = finite(turret.measuredRPM());
        s.duty = offSpeed ? turret.commandedDuty() : steadyDuty;
        s.kickerDuty = robot.kickerDuty(pollen);
        s.volts = finite(robot.batteryVolts());
        s.amps = finite(amps);
        s.loopMs = robot.updateDTSeconds * 1000;
        return s;
    }

    private static Double finite(double value) { return Double.isFinite(value) ? value : null; }
}
