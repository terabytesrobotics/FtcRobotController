package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.util.PIDController;

/** Parked for diagnosis. Not connected to driver commands or Dashboard. */
public final class CenterHeading {
    public static volatile boolean ENABLED = true;
    public static volatile double KP_PER_RAD = .65, KD_PER_RAD_SEC = .025, PUNCH = .04;
    private static final double MAX_TURN = .22, RAMP_PER_SEC = .8, RELEASE_SEC = .35;
    private static final double CENTER_RADIUS_IN = 12;
    private final PIDController yaw = new PIDController(0, 0, 0);
    private double manualGrace, turn, errorRad;
    private String state = "Idle";

    public String state() { return state; }
    public double errorDeg() { return Math.toDegrees(errorRad); }

    public DriveSignal apply(DriveSignal driver, Pose2D pose, double dt) {
        errorRad = Double.NaN;
        if (driver.getCounterclockwise() != 0) {
            manualGrace = RELEASE_SEC;
            return yieldTo(driver, "Manual");
        }
        if (!ENABLED) return yieldTo(driver, "Off");
        if (!(dt > 0 && dt <= .15)) return yieldTo(driver, "Loop gap");
        manualGrace = Math.max(0, manualGrace - dt);
        if (pose == null) return yieldTo(driver, "No pose");
        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        if (Math.hypot(x, y) < CENTER_RADIUS_IN) return yieldTo(driver, "Near center");
        double bearing = Math.atan2(-y, -x);
        errorRad = AngleUnit.normalizeRadians(bearing - pose.getHeading(AngleUnit.RADIANS));
        if (!Double.isFinite(errorRad)) return yieldTo(driver, "No bearing");
        double translation = Math.hypot(driver.getForward(), driver.getLeft());
        if (translation == 0) return yieldTo(driver, "Idle");
        if (manualGrace > 0) return yieldTo(driver, "Manual release");
        if (Math.abs(errorDeg()) < (turn == 0 ? 4 : 2)) return yieldTo(driver, "Aligned");

        // Keep the chosen direction across the +/-180 seam; don't differentiate a wrap.
        if (turn * errorRad < 0) {
            if (Math.abs(errorDeg()) > 175) errorRad -= Math.copySign(2 * Math.PI, errorRad);
            else return yieldTo(driver, "Changing direction");
        }
        yaw.kP = KP_PER_RAD;
        yaw.kD = KD_PER_RAD_SEC;
        double floor = PUNCH;
        if (!(yaw.kP >= 0 && yaw.kD >= 0 && floor >= 0 && floor <= MAX_TURN))
            return yieldTo(driver, "Check tuning");
        double raw = yaw.calculate(errorRad, 0, dt);
        if (!Double.isFinite(raw)) return yieldTo(driver, "Check tuning");
        // Let damping take power away, never push away from center. Soften slow nudges.
        double limit = Math.min(MAX_TURN, translation * .6);
        double demand = raw * errorRad > 0 ? Math.min(limit, Math.max(floor, Math.abs(raw))) : 0;
        double magnitude = Math.min(demand, Math.abs(turn) + RAMP_PER_SEC * dt);
        turn = Math.copySign(magnitude, errorRad);
        state = "Tracking";
        return new DriveSignal(driver.getForward(), driver.getLeft(), turn);
    }

    private DriveSignal yieldTo(DriveSignal driver, String reason) {
        state = reason;
        yaw.reset();
        turn = 0;
        return driver;
    }
}
