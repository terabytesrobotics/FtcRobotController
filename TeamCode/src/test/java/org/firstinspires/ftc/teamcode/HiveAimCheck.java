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
        double command = Math.max(-75, Math.min(75, expected));
        assert Math.abs(Turret.limitedHeading(bearing) - command) < 1e-6;
        assert Math.abs(Turret.servoPositionForHeading(bearing) - (0.5 - command / (350 * 1.16))) < 1e-6;
    }

    public static void main(String[] args) {
        assert Turret.servoPositionForHeading(0) == 0.5;
        assert Turret.servoPositionForHeading(45) < Turret.servoPositionForHeading(30);
        assert Turret.servoPositionForHeading(-45) > Turret.servoPositionForHeading(-30);
        assert Turret.servoPositionForHeading(60) < Turret.servoPositionForHeading(45);
        assert Turret.servoPositionForHeading(-60) > Turret.servoPositionForHeading(-45);
        assert Turret.servoPositionForHeading(75) < Turret.servoPositionForHeading(60);
        assert Turret.servoPositionForHeading(-75) > Turret.servoPositionForHeading(-60);
        assert Turret.servoPositionForHeading(90) == Turret.servoPositionForHeading(75);
        assert Turret.servoPositionForHeading(-90) == Turret.servoPositionForHeading(-75);
        assert Turret.limitedHeading(75.01) == 75 && Turret.limitedHeading(-75.01) == -75;
        HiveAim aim = new HiveAim();
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            double cellY = alliance == Robot.Alliance.RED ? -12 : 12;
            for (double x : new double[]{48, -48}) {
                for (double heading : new double[]{0, 90, -90, 180, 37, -179}) {
                    aim.update(pose(x, 10, heading), alliance);
                    check(aim.pollenDegrees(), x, heading, 4, cellY);
                    check(aim.nectarDegrees(), x, heading, -4, cellY);
                }
            }
        }
        aim.update(pose(0, 0, 0), Robot.Alliance.BLUE);
        assert aim.side().equals("Non-audience");
        aim.update(pose(1, 12, 0), Robot.Alliance.BLUE);
        assert Math.abs(aim.pollenDegrees()) < 1e-6 && Math.abs(aim.nectarDegrees()) < 1e-6;
        aim.update(pose(16, 12, 0), Robot.Alliance.BLUE);
        assert Double.isNaN(aim.pollenDegrees());
        aim.update(pose(57,-11,180), Robot.Alliance.RED);
        assert Math.abs(aim.rangeIn(true)-Math.hypot(33,1))<1e-6;
        assert Math.abs(aim.rangeIn(false)-Math.hypot(41,1))<1e-6;
        System.out.println("Hive aim checks passed");
    }
}
