package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.training.ShotGeometry;
import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// Team-measured CELL centers in F. Both tilt states have the same horizontal aim point.
@Config
public final class HiveAim {
    public static final double CELL_X_IN = ShotGeometry.CELL_X;
    public static final double CELL_Y_IN = ShotGeometry.CELL_Y;

    // Provisional pivot positions relative to the localization origin in R.
    public static double POLLEN_FORWARD_IN = ShotGeometry.POLLEN_FORWARD;
    public static double POLLEN_LEFT_IN = 0;
    public static double NECTAR_FORWARD_IN = ShotGeometry.NECTAR_FORWARD;
    public static double NECTAR_LEFT_IN = 0;

    private boolean audience = true;
    private double forwardIn, leftIn;

    void update(Pose2D robot, Robot.Alliance alliance) {
        double xIn = robot.getX(DistanceUnit.INCH);
        double yIn = robot.getY(DistanceUnit.INCH);
        double heading = robot.getHeading(AngleUnit.RADIANS);
        // Choose once from the robot center, not separately from each turret pivot.
        if (xIn != 0) audience = xIn > 0;
        double dx = (audience ? CELL_X_IN : -CELL_X_IN) - xIn;
        double dy = (alliance == Robot.Alliance.RED ? -CELL_Y_IN : CELL_Y_IN) - yIn;

        // Rotate the F displacement into R before subtracting the individual pivot offsets.
        forwardIn = dx * Math.cos(heading) + dy * Math.sin(heading);
        leftIn = -dx * Math.sin(heading) + dy * Math.cos(heading);
    }

    public String side() { return audience ? "Audience" : "Non-audience"; }

    public double pollenDegrees() { return bearing(POLLEN_FORWARD_IN, POLLEN_LEFT_IN); }
    public double nectarDegrees() { return bearing(NECTAR_FORWARD_IN, NECTAR_LEFT_IN); }

    public double rangeIn(boolean pollen) {
        double forward = forwardIn - (pollen ? POLLEN_FORWARD_IN : NECTAR_FORWARD_IN);
        double left = leftIn - (pollen ? POLLEN_LEFT_IN : NECTAR_LEFT_IN);
        return Math.hypot(forward, left);
    }

    private double bearing(double pivotForward, double pivotLeft) {
        double forward = forwardIn - pivotForward;
        double left = leftIn - pivotLeft;
        if (!Double.isFinite(forward) || !Double.isFinite(left)
                || Math.hypot(forward, left) < 1e-6) return Double.NaN;
        return Math.toDegrees(Math.atan2(left, forward));
    }
}
