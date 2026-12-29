package org.firstinspires.ftc.teamcode.training;

import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.WallStart;
import java.util.Collections;
import java.util.List;

import static java.lang.Math.*;

// Supervised single attempts. Only the driver can start a leg; HTTP edits can only stop or replan it.
public final class ShotRun {
    public enum Phase { HOLD, WALL_READY, DEPART, STAGED, READY, DRIVE, SPIN, FEED, REVIEW, ABORTED }
    private static final long MAX_LOOP_MS = 150, DRIVE_MS = 10000, SPIN_MS = 5000;
    private static final long SETTLE_MS = 350, SPEED_MS = 350;
    private static final double MAX_DRIVE = .20, MAX_TURN = .15;
    private final ShotLog log;
    private final ShotAdvisor.Target target;
    private final int pulseMs;
    private final boolean stageOnly;
    private WallStart wall;
    private Phase phase = Phase.HOLD;
    private String status = "Waiting for checks", awaitingId;
    private ShotAdvisor.Advice plan;
    private long revision = -1, lastTick, entered, stableSince = -1;
    private boolean released, wasConfirm;
    private DriveSignal drive = DriveSignal.ZERO;

    public ShotRun(ShotLog log, ShotAdvisor.Target target, int pulseMs) {
        this(log, target, pulseMs, null);
    }

    public ShotRun(ShotLog log, ShotAdvisor.Target target, int pulseMs, WallStart wall) {
        this.log = log;
        this.target = target;
        this.pulseMs = pulseMs;
        this.wall = wall;
        stageOnly = wall != null && pulseMs == 0 && target.seedFps == 0;
        if (log.practiceOnly() || log.unreadable() != 0) abort("Need intact real journal");
        else if (wall != null && (!inside(wall.stageXIn, wall.yIn) || wall.xIn * target.x <= 0))
            abort("Wall and target disagree");
        else if (!stageOnly && (pulseMs <= 0 || pulseMs > 250 || !Double.isFinite(target.seedFps) || target.seedFps <= 0))
            abort("Configure approved speed and feed pulse in INIT");
    }

    public Phase phase() { return phase; }
    public String status() { return status; }
    public ShotAdvisor.Advice plan() { return plan; }
    public DriveSignal drive() { return drive; }
    public boolean spinning() { return phase == Phase.SPIN || phase == Phase.FEED; }
    public boolean active() { return phase == Phase.DEPART || phase == Phase.DRIVE || spinning(); }
    public boolean staging() { return wall != null || phase == Phase.STAGED; }

    public void abort(String reason) {
        if (phase == Phase.ABORTED) return;
        phase = Phase.ABORTED;
        drive = DriveSignal.ZERO;
        status = reason + " | STOP and re-init";
    }

    // Called after outputs are zero and the attempt has been appended successfully.
    public void recorded(Shot shot) {
        if (phase != Phase.FEED || shot == null || shot.wheel != target.wheel
                || shot.id == null || shot.reviewed || shot.outcome != Shot.Outcome.UNKNOWN) {
            abort("Unexpected event");
            return;
        }
        awaitingId = shot.id;
        phase = Phase.REVIEW;
        status = "Stopped: review " + shot.source;
        plan = null;
        released = false;
        revision = -1;
    }

    private void refresh() {
        if (revision == log.revision()) return;
        released = false;
        plan = null;
        revision = log.revision();
        List<Shot> rows = log.snapshot();
        boolean found = awaitingId == null;
        int pending = 0;
        for (Shot row : rows) {
            if (row.id.equals(awaitingId)) {
                found = true;
                if (row.reviewed && row.note == Shot.Note.JAM) {
                    abort("Jam reported");
                    return;
                }
            }
            if (!row.reviewed) pending++;
        }
        if (!found) { abort("Attempt missing from journal"); return; }
        if (pending != 0) {
            phase = Phase.REVIEW;
            status = "Stopped: " + pending + " pending review(s)";
            return;
        }
        awaitingId = null;
        phase = Phase.HOLD;
        if (wall != null) return;
        plan = ShotAdvisor.choose(rows, Collections.singletonList(target));
        if (plan == null || !inside(plan.xIn, plan.yIn) || !Double.isFinite(plan.headingDeg)
                || plan.speedFps <= 0 || plan.speedFps > target.seedFps) abort("No valid test point");
    }

    // Convex outer lane in F, not a collision detector. Driver clears the full swept path.
    private boolean inside(double x, double y) {
        double along = copySign(1, target.x) * x, across = copySign(1, target.y) * y;
        return along >= 40 && along <= 51 && across > 0 && across <= 51;
    }

    private boolean stable(long now, boolean ok, long duration) {
        if (!ok) stableSince = -1;
        else if (stableSince < 0) stableSince = now;
        return ok && now - stableSince >= duration;
    }

    private void enter(Phase next, long now, String message) {
        phase = next;
        entered = now;
        stableSince = -1;
        status = message;
    }

    // Monotonic ms; F inches and CCW degrees. A missing current pose is NaN, never a cached pose.
    public void tick(long now, double x, double y, double heading, double measuredFps,
                     boolean driverOnline, boolean spotterOnline, boolean held, boolean confirm, boolean cancel) {
        drive = DriveSignal.ZERO;
        boolean pressed = confirm && !wasConfirm;
        wasConfirm = confirm;
        long gap = now - lastTick;
        lastTick = now;
        if (phase == Phase.ABORTED || phase == Phase.STAGED) return;
        if (cancel) { abort("Driver abort"); return; }
        String fault = !driverOnline ? "Driver disconnected" : !spotterOnline ? "Spotter offline"
                : !Double.isFinite(heading) || !Double.isFinite(x) || !Double.isFinite(y) ? "No live pose"
                : wall == null ? (inside(x,y) ? null : "Outside selected lane")
                : phase == Phase.DEPART ? (wall.inCorridor(x,y,heading) ? null : "Left departure corridor")
                : wall.matches(x,y,heading) ? null : "Check wall placement";
        if (active()) {
            if (fault != null) { abort(fault); return; }
            if (!held) { abort("Enable released"); return; }
            if (gap < 0 || gap > MAX_LOOP_MS) { abort("Loop watchdog"); return; }
            if (revision != log.revision()) { abort("Evidence changed during attempt"); return; }
        } else {
            refresh();
            if (phase == Phase.ABORTED || phase == Phase.REVIEW) return;
            if (fault != null || revision != log.revision()) {
                released = false;
                enter(Phase.HOLD, now, fault == null ? "Refreshing" : fault);
                return;
            }
            if (!held && !confirm) released = true;
            if (!released || !held || !pressed) {
                if (wall != null)
                    enter(Phase.WALL_READY, now, released ? "Straight drive only: hold LB, tap A" : "Release LB and A");
                else enter(Phase.READY, now, released ? "UP + clear? Hold LB, tap A" : "Release LB and A");
                return;
            }
            released = false;
            if (wall != null) enter(Phase.DEPART, now, "Straight departure | hold LB");
            else enter(Phase.DRIVE, now, "Driving | hold LB");
        }

        if (phase == Phase.DEPART) {
            if (now - entered >= DRIVE_MS) { abort("Departure timeout"); return; }
            double remaining = abs(x) - abs(wall.stageXIn);
            if (stable(now, abs(remaining) <= 1, SETTLE_MS)) {
                wall = null;
                revision = -1;
                released = false;
                if (stageOnly) enter(Phase.STAGED, now, "Stopped | no shots enabled | STOP to finish");
                else enter(Phase.HOLD, now, "Staged | release LB and A, check pose");
            } else if (remaining > 1) {
                drive = new DriveSignal(min(MAX_DRIVE, .06 * remaining), 0, 0);
            }
            return;
        }

        double dx = plan.xIn - x, dy = plan.yIn - y;
        double distance = hypot(dx, dy), yaw = IEEEremainder(plan.headingDeg - heading, 360);
        boolean aligned = distance <= 1 && abs(yaw) <= 2;
        long elapsed = now - entered;
        if (phase == Phase.DRIVE) {
            if (elapsed >= DRIVE_MS) { abort("Drive timeout"); return; }
            if (stable(now, aligned, SETTLE_MS)) {
                enter(Phase.SPIN, now, "At point | checking speed");
            } else if (!aligned) {
                double h = toRadians(heading);
                double scale = distance <= 1 ? 0 : min(.06, MAX_DRIVE / distance);
                double turn = abs(yaw) <= 2 ? 0 : max(-MAX_TURN, min(MAX_TURN, yaw * .02));
                drive = new DriveSignal(scale * (dx*cos(h) + dy*sin(h)),
                        scale * (-dx*sin(h) + dy*cos(h)), turn);
            }
        } else if (!aligned) abort("Moved off target");
        else if (!Double.isFinite(measuredFps) || measuredFps < -1 || measuredFps > 1.15 * plan.speedFps)
            abort("Check encoder/speed");
        else if (phase == Phase.SPIN) {
            if (elapsed >= SPIN_MS) abort("Spin timeout");
            else if (stable(now, abs(measuredFps / plan.speedFps - 1) <= .04, SPEED_MS))
                enter(Phase.FEED, now, "Single feed");
        } else if (elapsed >= pulseMs) abort("No shot signature; check feed");
    }
}
