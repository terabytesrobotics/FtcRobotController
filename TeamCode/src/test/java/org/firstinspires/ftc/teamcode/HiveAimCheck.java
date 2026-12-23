package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

// Independent check: rotate the pivot into F instead of rotating the target into R.
public final class HiveAimCheck {
    private static Pose2D pose(double x, double y, double heading) {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, heading);
    }

    private static void check(double bearing, double x, double heading, double pivot, double cellY) {
        double pivotX = x + pivot * Math.cos(Math.toRadians(heading));
        double pivotY = 10 + pivot * Math.sin(Math.toRadians(heading));
        double fieldAngle = Math.toDegrees(Math.atan2(cellY - pivotY, Math.copySign(20, x) - pivotX));
        double expected = AngleUnit.normalizeDegrees(fieldAngle - heading);
        assert Math.abs(expected - bearing) < 1e-6;
        assert Math.abs(Turret.limitedHeading(bearing) - Math.max(-15, Math.min(15, expected))) < 1e-6;
    }

    public static void main(String[] args) {
        HiveAim aim = new HiveAim();
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            double cellY = alliance == Robot.Alliance.RED ? -13.25 : 13.25;
            for (double x : new double[]{48, -48}) {
                for (double heading : new double[]{0, 90, -90, 180, 37, -179}) {
                    aim.update(pose(x, 10, heading), alliance);
                    check(aim.pollenDegrees(), x, heading, -4, cellY);
                    check(aim.nectarDegrees(), x, heading, 4, cellY);
                }
            }
        }
        aim.update(pose(0, 0, 0), Robot.Alliance.BLUE);
        assert aim.side().equals("Non-audience");
        aim.update(pose(1, 13.25, 0), Robot.Alliance.BLUE);
        assert Math.abs(aim.pollenDegrees()) < 1e-6 && Math.abs(aim.nectarDegrees()) < 1e-6;
        aim.update(pose(16, 13.25, 0), Robot.Alliance.BLUE);
        assert Double.isNaN(aim.nectarDegrees());
        System.out.println("Hive aim checks passed");
    }
}
