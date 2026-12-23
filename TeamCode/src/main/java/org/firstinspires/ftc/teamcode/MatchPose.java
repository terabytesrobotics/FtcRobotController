package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

// Field F only. READY means that Pinpoint can report odometry, not that its origin is known.
@Config
public final class MatchPose {
    // Optional known physical reference, in F. Empty until measured by the team.
    public static String REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = "";
    private static final String KEY = "last-field-pose-v1";
    private static final long MAX_AGE_MS = 150_000;
    private static final long SAVE_PERIOD_MS = 1000;
    private static final double FIELD_LIMIT_MM = 72 * 25.4;
    // Conservative discontinuity checks, not an estimate of robot performance.
    private static final double MAX_MM_PER_SEC = 6000;
    private static final double MAX_DEG_PER_SEC = 1080;
    private static final double POSITION_TOLERANCE_MM = 25;
    private static final double HEADING_TOLERANCE_DEG = 3;
    private final SharedPreferences store;
    private final String alliance;
    private long savedAt;
    private Pose2D saved;
    private Pose2D pending;
    private Pose2D previous;
    private long previousAt;
    private boolean trusted;
    private String status = "UNTRUSTED";

    MatchPose(SharedPreferences store, String alliance) {
        this.store = store;
        this.alliance = alliance;
        String data = store.getString(KEY, "");
        String[] fields = data.split(",", -1);
        if (fields.length != 5 || !alliance.equals(fields[0])) return;
        try {
            savedAt = Long.parseLong(fields[1]);
            double x = Double.parseDouble(fields[2]);
            double y = Double.parseDouble(fields[3]);
            double heading = Double.parseDouble(fields[4]);
            if (valid(x, y, heading)) {
                saved = new Pose2D(DistanceUnit.MM, x, y, AngleUnit.DEGREES, heading);
            }
        } catch (NumberFormatException ignored) {
            // A malformed snapshot must never become a recovery candidate.
        }
    }

    static boolean valid(double xMm, double yMm, double headingDeg) {
        return Math.abs(xMm) <= FIELD_LIMIT_MM && Math.abs(yMm) <= FIELD_LIMIT_MM
                && Math.abs(headingDeg) <= 180;
    }

    static boolean valid(Pose2D pose) {
        return valid(pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                pose.getHeading(AngleUnit.DEGREES));
    }

    Pose2D candidate(long now) {
        return savedAt > 0 && now >= savedAt && now - savedAt <= MAX_AGE_MS ? saved : null;
    }

    Pose2D reference() {
        String[] fields = REFERENCE_ALLIANCE_X_IN_Y_IN_DEG.split(",", -1);
        if (fields.length != 4 || !alliance.equalsIgnoreCase(fields[0].trim())) return null;
        try {
            double x = Double.parseDouble(fields[1]) * 25.4;
            double y = Double.parseDouble(fields[2]) * 25.4;
            double heading = Double.parseDouble(fields[3]);
            if (valid(x, y, heading)) return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.DEGREES, heading);
        } catch (NumberFormatException ignored) {
            // A partially edited Dashboard value is not a valid reference.
        }
        return null;
    }

    void invalidate(String reason) {
        pending = null;
        previous = null;
        trusted = false;
        status = "UNTRUSTED: " + reason;
    }

    void confirmLive(Pose2D live, long now) {
        if (!valid(live)) return;
        pending = null;
        trusted = true;
        status = "TRACKING: live confirmed";
        previous = live;
        previousAt = now;
        save(live, now);
    }

    void verifyNextRead(Pose2D requested) {
        trusted = false;
        previous = null;
        pending = requested;
        status = "Verifying Pinpoint write";
    }

    void observe(Pose2D live, long now) {
        double x = live.getX(DistanceUnit.MM);
        double y = live.getY(DistanceUnit.MM);
        double heading = live.getHeading(AngleUnit.DEGREES);
        if (!valid(x, y, heading)) {
            invalidate("invalid pose");
            return;
        }
        Pose2D expected = pending != null ? pending : previous;
        if (expected != null) {
            double dt = pending != null ? 0 : Math.max(0, now - previousAt) / 1000.0;
            double errorMm = Math.hypot(x - expected.getX(DistanceUnit.MM), y - expected.getY(DistanceUnit.MM));
            double errorDeg = AngleUnit.normalizeDegrees(heading - expected.getHeading(AngleUnit.DEGREES));
            if (errorMm > POSITION_TOLERANCE_MM + dt * MAX_MM_PER_SEC
                    || Math.abs(errorDeg) > HEADING_TOLERANCE_DEG + dt * MAX_DEG_PER_SEC) {
                invalidate(pending != null ? "pose write not verified" : "pose jump");
                return;
            }
        }
        if (pending != null) {
            pending = null;
            trusted = true;
            status = "TRACKING: pose verified";
            save(live, now);
        }
        if (!trusted) return;
        previous = live;
        previousAt = now;
        if (saved == null || now < savedAt || now - savedAt >= SAVE_PERIOD_MS) {
            save(live, now);
        }
    }

    void save(Pose2D pose, long now) {
        if (!trusted) return;
        double x = pose.getX(DistanceUnit.MM);
        double y = pose.getY(DistanceUnit.MM);
        double h = pose.getHeading(AngleUnit.DEGREES);
        if (!valid(x, y, h)) return;
        saved = pose;
        savedAt = now;
        // One coherent value, immediately available in-process and persisted asynchronously.
        store.edit().putString(KEY, alliance + "," + now + "," + x + "," + y + "," + h).apply();
    }

    boolean trusted() { return trusted; }
    String status() { return status; }

    String recoveryLabel(long now) {
        if (candidate(now) == null) return "Unavailable";
        return String.format(Locale.US, "%.1f, %.1f in, %.1f deg (%d s old)",
                saved.getX(DistanceUnit.INCH), saved.getY(DistanceUnit.INCH),
                saved.getHeading(AngleUnit.DEGREES), (now - savedAt) / 1000);
    }
}
