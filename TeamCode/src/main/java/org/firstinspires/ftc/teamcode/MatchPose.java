package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;
import java.util.function.Predicate;

// Pinpoint owns the live field pose. This class records it and compares OpMode boundaries.
@Config
public final class MatchPose {
    public static String REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = "";
    private static final String KEY = "last-field-pose-v1";
    private static final long MAX_AGE_MS = 150_000;
    private static final long SAVE_PERIOD_MS = 1000;
    private static final double FIELD_LIMIT_IN = 72;
    private static final double WARN_IN_PER_SEC = 120;
    private static final double WARN_DEG_PER_SEC = 540;
    private final SharedPreferences store;
    private final String alliance;
    // Freeze the incoming snapshot so this run's checkpoints cannot erase the handoff comparison.
    private Pose2D incoming;
    private long incomingAt, lastSave;
    private Pose2D previous;
    private String handoff = "No recent same-alliance pose";
    private boolean firstRead = true;
    private boolean startAttempted, startWritten;
    private double distanceIn, turnDeg, speedInSec, turnDegSec;
    private String warning = "None";

    MatchPose(SharedPreferences store, String alliance) {
        this.store = store;
        this.alliance = alliance;
        String[] fields = store.getString(KEY, "").split(",", -1);
        if (fields.length != 5 || !alliance.equals(fields[0])) return;
        try {
            incomingAt = Long.parseLong(fields[1]);
            incoming = parsePose(fields, 2, DistanceUnit.MM);
        } catch (NumberFormatException ignored) {
            // Malformed timestamps are not recovery candidates.
        }
    }

    private static Pose2D parsePose(String[] fields, int start, DistanceUnit unit) {
        try {
            double x = Double.parseDouble(fields[start]);
            double y = Double.parseDouble(fields[start + 1]);
            double h = Double.parseDouble(fields[start + 2]);
            if (Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h))
                return new Pose2D(unit, x, y, AngleUnit.DEGREES, h);
        } catch (NumberFormatException ignored) {
            // Incomplete Dashboard entries or damaged snapshots.
        }
        return null;
    }

    static boolean finite(Pose2D pose) {
        return pose != null && Double.isFinite(pose.getX(DistanceUnit.MM))
                && Double.isFinite(pose.getY(DistanceUnit.MM))
                && Double.isFinite(pose.getHeading(AngleUnit.DEGREES));
    }

    Pose2D candidate(long now) {
        return incomingAt > 0 && now >= incomingAt && now - incomingAt <= MAX_AGE_MS ? incoming : null;
    }

    Pose2D reference() {
        String[] fields = REFERENCE_ALLIANCE_X_IN_Y_IN_DEG.split(",", -1);
        if (fields.length != 4 || !alliance.equalsIgnoreCase(fields[0].trim())) return null;
        Pose2D pose = parsePose(fields, 1, DistanceUnit.INCH);
        return pose != null && !outsideField(pose) ? pose : null;
    }

    private static boolean outsideField(Pose2D pose) {
        return Math.abs(pose.getX(DistanceUnit.INCH)) > FIELD_LIMIT_IN
                || Math.abs(pose.getY(DistanceUnit.INCH)) > FIELD_LIMIT_IN;
    }

    private static double distance(Pose2D a, Pose2D b) {
        return Math.hypot(a.getX(DistanceUnit.INCH) - b.getX(DistanceUnit.INCH),
                a.getY(DistanceUnit.INCH) - b.getY(DistanceUnit.INCH));
    }

    private static double turn(Pose2D a, Pose2D b) {
        return AngleUnit.normalizeDegrees(a.getHeading(AngleUnit.DEGREES) - b.getHeading(AngleUnit.DEGREES));
    }

    void resetDelta() {
        previous = null;
    }

    // Auto INIT only. A fresh Robot owns each attempt. Later samples are readback, never a reset.
    String initializeAuto(Pose2D start, Pose2D live, Predicate<Pose2D> write) {
        if (!startAttempted) {
            if (!finite(live)) return "Waiting for Pinpoint";
            startAttempted = true;
            startWritten = write.test(start);
            live = null; // The incoming sample predates the write.
        }
        if (!startWritten) return "Pose write failed - STOP and re-init";
        if (!finite(live)) return "Waiting for live readback";
        return autoReady(start, live)
                ? "Readback matches start" : "Live pose differs from start - check placement";
    }

    boolean autoReady(Pose2D start, Pose2D live) {
        return startWritten && finite(live) && distance(live, start) <= 25.4
                && Math.abs(turn(live, start)) <= 2;
    }

    void observe(Pose2D live, long now, double dt) {
        if (firstRead) {
            firstRead = false;
            if (candidate(now) != null) {
                handoff = String.format(Locale.US, "%.1f s | %.1f in | %+.1f deg",
                        (now - incomingAt) / 1000.0, distance(live, incoming), turn(live, incoming));
            }
        }
        distanceIn = previous == null ? 0 : distance(live, previous);
        turnDeg = previous == null ? 0 : turn(live, previous);
        speedInSec = dt > 0 ? distanceIn / dt : 0;
        turnDegSec = dt > 0 ? turnDeg / dt : 0;
        previous = live;
        // Diagnostic only. Keep the last anomaly visible even after a single bad-looking sample.
        if (outsideField(live) || speedInSec > WARN_IN_PER_SEC || Math.abs(turnDegSec) > WARN_DEG_PER_SEC) {
            warning = String.format(Locale.US, "%s%.1f in/s, %+.1f deg/s",
                    outsideField(live) ? "Outside field | " : "", speedInSec, turnDegSec);
        }
    }

    void checkpoint(Pose2D live, long now, boolean force) {
        if (!finite(live) || (!force && now >= lastSave && now - lastSave < SAVE_PERIOD_MS)) return;
        lastSave = now;
        store.edit().putString(KEY, alliance + "," + now + "," + live.getX(DistanceUnit.MM)
                + "," + live.getY(DistanceUnit.MM) + "," + live.getHeading(AngleUnit.DEGREES)).apply();
    }

    void report(Telemetry telemetry, long now) {
        telemetry.addData("Localization / Handoff", handoff);
        telemetry.addData("Localization / Last warning", warning);
        if (previous != null) {
            telemetry.addData("Localization / Position delta (in)", distanceIn);
            telemetry.addData("Localization / Heading delta (deg)", turnDeg);
            telemetry.addData("Localization / Translation speed (in/s)", speedInSec);
            telemetry.addData("Localization / Angular velocity (deg/s)", turnDegSec);
        }
        telemetry.addData("Saved pose", candidate(now) == null ? "Unavailable" :
                String.format(Locale.US, "%.1f, %.1f in, %.1f deg (%d s old)",
                        incoming.getX(DistanceUnit.INCH), incoming.getY(DistanceUnit.INCH),
                        incoming.getHeading(AngleUnit.DEGREES), (now - incomingAt) / 1000));
    }
}
