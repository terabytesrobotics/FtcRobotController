package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;

abstract class BioBuzzTeleOp extends BioBuzzOpMode {
    private static final double DEADBAND = .05;
    private boolean shootersEnabled;
    private boolean previousBumper;

    BioBuzzTeleOp(Alliance alliance) {
        super(alliance);
    }

    @Override public void start() {
        previousBumper = gamepad1.right_bumper;
    }

    @Override protected final void updateCommands() {
        double forward = axis(-gamepad1.left_stick_y);
        double left = axis(-gamepad1.left_stick_x);
        double ccw = axis(-gamepad1.right_stick_x);
        robot.driveRobotRelative(new DriveSignal(forward, left, ccw));
        recoveryControls(forward == 0 && left == 0 && ccw == 0);

        robot.aimAtAllianceHive();
        if (gamepad1.right_bumper && !previousBumper) shootersEnabled = !shootersEnabled;
        previousBumper = gamepad1.right_bumper;
        robot.setShootersEnabled(shootersEnabled);
        int speedSteps = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        robot.adjustShooterSpeed(speedSteps);

        robot.collect(axis(gamepad1.left_trigger));
        robot.feedShooters(gamepad1.right_trigger > DEADBAND);
    }

    private static double axis(double value) {
        return Math.abs(value) < DEADBAND ? 0 : value;
    }
}
