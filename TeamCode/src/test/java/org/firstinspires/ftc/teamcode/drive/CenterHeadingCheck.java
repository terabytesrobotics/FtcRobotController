package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.WallStart;

public final class CenterHeadingCheck {
    private static Pose2D pose(double x, double y, double deg) {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, deg);
    }

    public static void main(String[] args) {
        for (Alliance side : Alliance.values()) {
            CenterHeading assist = new CenterHeading();
            Pose2D start = new WallStart(side).pose();
            double yaw = start.getHeading(AngleUnit.RADIANS);
            DriveSignal up = DriveSignal.fromFieldDriver(0, -1, 0, side, yaw);
            assert assist.apply(DriveSignal.ZERO, start, .02) == DriveSignal.ZERO;
            for (int i = 1; i <= 30; i++) {
                DriveSignal result = assist.apply(up, start, .02);
                assert Math.abs(assist.errorDeg() + 30.14) < .02;
                assert result.getLeft() == up.getLeft() && result.getForward() == up.getForward();
                assert Math.abs(result.getCounterclockwise() + Math.min(.22, .016 * i)) < 1e-6;
            }
            DriveSignal manual = DriveSignal.fromFieldDriver(0, -1, 1, side, yaw);
            assert assist.apply(manual, start, .02) == manual;
            for (int i = 0; i < 17; i++) assert assist.apply(up, start, .02) == up;
            assert Math.abs(assist.apply(up, start, .02).getCounterclockwise() + .016) < 1e-6;
            assert assist.apply(DriveSignal.ZERO, start, .02) == DriveSignal.ZERO;
            assert assist.apply(up, null, .02) == up;
            assert assist.apply(up, start, .3) == up;
            assert assist.apply(up, pose(1, 0, 0), .02) == up;
            CenterHeading.ENABLED = false;
            assert assist.apply(up, start, .02) == up;
            CenterHeading.ENABLED = true;
        }
        CenterHeading a = new CenterHeading();
        DriveSignal d = new DriveSignal(.5, 0, 0);
        assert a.apply(d, pose(-40,0,-3), .02) == d;
        assert a.apply(d, pose(-40,0,-5), .02).getCounterclockwise() > 0;
        assert a.apply(d, pose(-40,0,-1), .02) == d;
        assert a.apply(d, pose(40,0,-174), .02).getCounterclockwise() < 0;
        assert a.apply(d, pose(40,0,-179), .02) == d;
        assert a.apply(d, pose(-40,0,-179), .02).getCounterclockwise() > 0;
        assert a.apply(d, pose(-40,0,179), .02).getCounterclockwise() > 0;
        assert a.apply(d, pose(-40,0,160), .02) == d;
        assert a.apply(d, pose(-40,0,160), .02).getCounterclockwise() < 0;
        System.out.println("Both wall starts, ramp, manual priority, neutral, pose, wrap and deadband passed");
    }
}
