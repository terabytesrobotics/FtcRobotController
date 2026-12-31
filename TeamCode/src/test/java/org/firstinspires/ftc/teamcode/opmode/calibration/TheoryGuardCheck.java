package org.firstinspires.ftc.teamcode.opmode.calibration;

import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.MecanumMixer;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

public final class TheoryGuardCheck {
    public static void main(String[] args) {
        TheoryGuard guard = new TheoryGuard();
        guard.arm(0, 7, 65534);
        for (int i = 1; i <= 50; i++) assert guard.sample(i * 20, 7, 65534, false) == null;
        assert guard.sample(1020, 7, 65535, true) == null;
        assert guard.sample(1040, 7, 0, true) == null;
        for (int i = 1; i <= 50; i++) assert guard.sample(1040 + i * 20, 7, i, true) == null;
        assert guard.sample(2140, 7, 50, true) == null;
        assert guard.sample(2239, 7, 49, true) == null;
        assert "GAMEPAD_1_STALE".equals(guard.timingFault(2240));
        assert "GAMEPAD_1_STALE".equals(guard.sample(2241, 7, 51, false));
        assert guard.trip("GAMEPAD_1_STALE");
        assert !guard.trip("LIMELIGHT_USB_DETACHED");
        assert "GAMEPAD_1_STALE".equals(guard.fault());
        TheoryGuard stalled = new TheoryGuard();
        stalled.arm(0, 1, 10);
        assert "LOOP_STALL".equals(stalled.timingFault(200));
        assert "GAMEPAD_1_LOST_OR_CHANGED".equals(stalled.sample(10, -1, 11, false));
        assert "GAMEPAD_1_LOST_OR_CHANGED".equals(stalled.sample(15, 2, 12, false));
        assert TheoryGuard.linkFault(true, 250) == null;
        assert "LIMELIGHT_DATA_STALE".equals(TheoryGuard.linkFault(true, 251));
        assert "DRIVER_STATION_DISCONNECTED".equals(TheoryGuard.linkFault(false, 20));
        System.out.println("Guard checks passed: idle, held stick, sequence wrap, stale, stall, latch and links");

        assert DriveSignal.fromDriver(.01, -.04, .04) == DriveSignal.ZERO;
        assert DriveSignal.fromDriver(0,-1,0).getForward() == .75;
        assert DriveSignal.fromDriver(.5,0,0).getLeft() == -.375;
        assert DriveSignal.fromDriver(0,0,1).getCounterclockwise() == .50;
        assert DriveSignal.fromDriver(0,0,-.5).getCounterclockwise() == -.25;
        for (int x = -10; x <= 10; x++) for (int y = -10; y <= 10; y++) {
            WheelPowers original = MecanumMixer.mix(new DriveSignal(-y / 10., -x / 10., 0));
            WheelPowers limited = MecanumMixer.mix(DriveSignal.fromDriver(x / 10., y / 10., 0));
            assert Math.abs(original.getFrontLeft() * .75 - limited.getFrontLeft()) < 1e-9;
            assert Math.abs(original.getFrontRight() * .75 - limited.getFrontRight()) < 1e-9;
        }
        System.out.println("Direct drive signs, deadband, turning and 441 translation cases passed");

        for (Alliance side : Alliance.values()) {
            double sign = side == Alliance.RED ? 1 : -1;
            for (int degrees = -180; degrees <= 180; degrees += 15) {
                double heading = Math.toRadians(degrees);
                assert DriveSignal.fromFieldDriver(.04, -.04, .04, side, heading) == DriveSignal.ZERO;
                for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) {
                    assert DriveSignal.fromFieldDriver(x, y, 0, side, heading).getCounterclockwise() == 0;
                    assert DriveSignal.fromFieldDriver(x, y, -.04, side, heading).getCounterclockwise() == 0;
                    DriveSignal d = DriveSignal.fromFieldDriver(x, y, .6, side, heading);
                    assert Math.abs(d.getCounterclockwise() - .3) < 1e-9;
                    double f = d.getForward(), l = d.getLeft();
                    double fieldX = f * Math.cos(heading) - l * Math.sin(heading);
                    double fieldY = f * Math.sin(heading) + l * Math.cos(heading);
                    if (x != 0 || y != 0) {
                        assert Math.abs(fieldX * y + fieldY * x) < 1e-9;
                        assert sign * (fieldX * x - fieldY * y) > 0;
                        assert Math.abs(Math.abs(f) + Math.abs(l) - .75) < 1e-9;
                    }
                }
            }
        }
        // Rear against the audience wall, facing away: Red up is robot-right.
        assert DriveSignal.fromFieldDriver(0, -1, 0, Alliance.RED, Math.PI).getLeft() < -.749;
        assert DriveSignal.fromFieldDriver(1, 0, 0, Alliance.RED, Math.PI).getForward() < -.749;
        assert DriveSignal.fromFieldDriver(0, -1, 0, Alliance.BLUE, 0).getLeft() == -.75;
        assert DriveSignal.fromFieldDriver(1, 0, 0, Alliance.BLUE, 0).getForward() == -.75;
        assert DriveSignal.sticksNeutral(.04, -.04, 0) && !DriveSignal.sticksNeutral(0, -1, 0);
        for (double h : new double[]{Double.NaN, Double.POSITIVE_INFINITY}) {
            DriveSignal turn = DriveSignal.fromFieldDriver(1, -1, -1, Alliance.RED, h);
            assert turn.getLeft() == 0 && turn.getForward() == 0 && turn.getCounterclockwise() == -.5;
        }
        System.out.println("Alliance field drive: both views, 25 headings, mixed inputs and missing heading passed");
    }
}
