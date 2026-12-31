package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotDetector;
import com.acmerobotics.dashboard.config.Config;

import static java.lang.Math.*;

/** Two wall plans, expressed once in Red field coordinates. Time is monotonic ms since START. */
@Config
public final class PreloadAuto {
    public static volatile double DOWN_DELAY_SEC = 8;
    public enum Plan { UP, DOWN_PARK }
    public enum Phase { WAIT, SPIN, FEED, CLEAR, STRAFE, DONE, ABORT }
    public static final int PRELOADS = 4;
    private static final double START_X = WallStart.FIELD_LENGTH / 2 - WallStart.REAR;
    private static final double CLEAR_X = 40, PARK_Y = 58;
    private static final long READY_MS = 250, PULSE_MS = 250, MAX_GAP_MS = 200;
    private static final long TRANSPORT_MS = 400, LOAD_WINDOW_MS = 700, CLEAR_WHEEL_MS = 350;
    private static final int MAX_EMPTY_PULSES = 5;
    private static final long SHOT_TIMEOUT_MS = 5000, VOLLEY_MS = 10000, LEG_MS = 6000;
    private final int side;
    public final Plan plan;
    public final Pose2D start, clear, park;
    private long delayMs;
    private boolean started;
    private long lastMs, entered, stable = -1, volleyStart, progressAt, speedWait;
    private String feedStatus = "Waiting for START";
    private double bestRemaining;
    private final ShotDetector detector = new ShotDetector(Shot.Wheel.POLLEN);
    private int pulses, loads, emptyPulses;
    private long pulseEnd = -1, lastLoad;
    private Phase phase = Phase.WAIT;
    private String reason = "";
    private DriveSignal drive = DriveSignal.ZERO;

    public PreloadAuto(Robot.Alliance alliance, Plan plan) {
        this.plan = plan;
        side = alliance == Robot.Alliance.RED ? 1 : -1;
        start = field(plan == Plan.UP ? START_X : -START_X, -HiveAim.CELL_Y_IN);
        clear = field(-CLEAR_X, -HiveAim.CELL_Y_IN);
        park = field(-CLEAR_X, -PARK_Y);
    }

    public void start(boolean ready, double delaySec) {
        if (started) return;
        started = true;
        if (!ready) abort("Start readback not verified");
        if (plan == Plan.DOWN_PARK) {
            if (!(delaySec >= 1 && delaySec <= 12)) abort("Delay must be 1-12 s");
            delayMs = Math.round(1000 * delaySec);
        }
    }

    private Pose2D field(double redX, double redY) {
        boolean towardAudience = side * redX < 0;
        return new Pose2D(DistanceUnit.INCH, side * redX, side * redY,
                AngleUnit.DEGREES, towardAudience ? 0 : 180);
    }

    public Phase phase() { return phase; }
    public String reason() { return reason; }
    public DriveSignal drive() { return drive; }
    public int pulses() { return pulses; }
    public int loads() { return loads; }
    public String feedStatus() { return phase == Phase.ABORT ? reason : feedStatus; }
    public boolean spin() { return phase == Phase.SPIN || phase == Phase.FEED; }
    public boolean feed() { return phase == Phase.FEED; }
    public boolean finished() { return phase == Phase.ABORT || phase == Phase.DONE; }

    public void abort(String why) {
        if (finished()) return;
        phase = Phase.ABORT;
        reason = why;
        drive = DriveSignal.ZERO;
    }

    private void enter(Phase next, long now) {
        phase = next;
        entered = progressAt = now;
        speedWait = now;
        bestRemaining = Double.POSITIVE_INFINITY;
        stable = -1;
    }

    public void tick(long now, Pose2D pose, boolean connected, boolean shotValid, double speedRatio,
                     boolean cellUp) {
        drive = DriveSignal.ZERO;
        if (finished()) return;
        if (!started) { abort("Missing START"); return; }
        if (!connected) { abort("Driver Station disconnected"); return; }
        if (!MatchPose.finite(pose)) { abort("No live Pinpoint"); return; }
        if (now < lastMs || now - lastMs > MAX_GAP_MS) { abort("Loop gap"); return; }
        lastMs = now;
        if (now >= 29000) { abort("AUTO time limit"); return; }
        double heading = pose.getHeading(AngleUnit.DEGREES);
        double yaw = AngleUnit.normalizeDegrees(start.getHeading(AngleUnit.DEGREES) - heading);
        if (phase == Phase.CLEAR || phase == Phase.STRAFE) {
            driveLeg(now, pose, yaw);
            return;
        }
        double dx = pose.getX(DistanceUnit.INCH) - start.getX(DistanceUnit.INCH);
        double dy = pose.getY(DistanceUnit.INCH) - start.getY(DistanceUnit.INCH);
        if (hypot(dx, dy) > 1 || abs(yaw) > 2) { abort("Off start pose"); return; }
        if (phase == Phase.WAIT) {
            if (now < delayMs) { feedStatus = "Start delay"; return; }
            volleyStart = now;
            enter(Phase.SPIN, now);
        }
        if (!shotValid) { abort("Check theory or aim"); return; }
        if (!Double.isFinite(speedRatio) || speedRatio < -.03 || speedRatio > 1.15) {
            abort("Check Pollen speed"); return;
        }
        // Keep time for both park legs. Never authorize a feed from the timer.
        if (now - volleyStart >= VOLLEY_MS || (plan == Plan.DOWN_PARK && now >= 16000)) {
            feedStatus = reason = "Volley window closed: " + feedStatus;
            enter(plan == Plan.DOWN_PARK ? Phase.CLEAR : Phase.DONE, now);
            return;
        }
        // The target is fixed at the wall. Use the Pollen detector in target-relative
        // units, including after transport stops: a ball can still be in transit.
        if (loads == PRELOADS) {
            if (now - lastLoad >= CLEAR_WHEEL_MS) {
                feedStatus = "Four loads detected";
                enter(plan == Plan.DOWN_PARK ? Phase.CLEAR : Phase.DONE, now);
            }
            return;
        }
        boolean recentFeed = feed() || (pulseEnd >= 0 && now - pulseEnd <= LOAD_WINDOW_MS);
        if (detector.sample(now, true, 1, speedRatio, Double.NaN) && recentFeed) {
            loads++;
            lastLoad = now;
            emptyPulses = 0;
            if (feed()) enter(Phase.SPIN, now);
            feedStatus = loads == PRELOADS ? "Clearing final load" : "Recovering";
            return;
        }
        if (emptyPulses >= MAX_EMPTY_PULSES) {
            feedStatus = "Waiting for late load";
            if (!recentFeed) abort("No load in five pulses - check transport");
            return;
        }
        boolean atSpeed = abs(speedRatio - 1) <= .04;
        if (phase == Phase.SPIN) {
            // CellGate retains its last confirmed UP through visibility gaps.
            if (!atSpeed) {
                stable = -1;
                feedStatus = "Pollen outside +/-4%";
                if (now - speedWait >= SHOT_TIMEOUT_MS) abort("No stable wheel speed");
            } else {
                if (stable < 0) stable = now;
                if (now - stable < READY_MS) feedStatus = "Settling speed";
                else if (pulseEnd >= 0 && now - pulseEnd < TRANSPORT_MS) feedStatus = "In transit";
                else {
                    speedWait = now;
                    feedStatus = cellUp ? "Feeding" : "Waiting for UP";
                    if (cellUp) {
                        pulses++;
                        enter(Phase.FEED, now);
                    }
                }
            }
        } else if (!cellUp || !atSpeed || now - entered >= PULSE_MS) {
            pulseEnd = now;
            emptyPulses++;
            feedStatus = !cellUp ? "Lost UP" : !atSpeed ? "Speed dip" : "Pulse complete";
            enter(Phase.SPIN, now);
        }
    }

    // DOWN starts facing inward. Pull clear of the end-wall FLOWER before strafing right.
    private void driveLeg(long now, Pose2D pose, double yaw) {
        boolean forward = phase == Phase.CLEAR;
        Pose2D goal = forward ? clear : park;
        double dx = side * (goal.getX(DistanceUnit.INCH) - pose.getX(DistanceUnit.INCH));
        double dy = side * (goal.getY(DistanceUnit.INCH) - pose.getY(DistanceUnit.INCH));
        double remaining = forward ? dx : -dy;
        double crossTrack = forward ? dy : dx;
        double length = forward ? START_X - CLEAR_X : PARK_Y - HiveAim.CELL_Y_IN;
        if (abs(yaw) > 6 || abs(crossTrack) > 3 || remaining < -2 || remaining > length + 1) {
            abort("Outside park corridor"); return;
        }
        if (now - entered >= LEG_MS) { abort("Park leg timeout"); return; }
        if (remaining <= 1) {
            if (stable < 0) stable = now;
            if (now - stable >= 250) enter(forward ? Phase.STRAFE : Phase.DONE, now);
            return;
        }
        stable = -1;
        if (remaining < bestRemaining - .5) {
            bestRemaining = remaining;
            progressAt = now;
        }
        if (now - progressAt > 800) { abort("No park progress"); return; }
        double speed = min(.20, max(.10, .04 * remaining));
        double turn = max(-.08, min(.08, .018 * yaw));
        drive = new DriveSignal(forward ? speed : 0, forward ? 0 : -speed, turn);
    }
}
