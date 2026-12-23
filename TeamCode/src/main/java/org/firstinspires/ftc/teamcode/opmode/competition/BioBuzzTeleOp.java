package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

abstract class BioBuzzTeleOp extends BioBuzzOpMode {
    private static final double DEADBAND = .05;
    private static final double HEADING_STEP_DEG = 5;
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

        Turret nectar = robot.nectarTurret;
        if (gamepad1.right_bumper && !previousBumper) nectar.setEnabled(!nectar.isEnabled());
        previousBumper = gamepad1.right_bumper;
        int speedSteps = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        int turnSteps = (gamepad1.dpadLeftWasPressed() ? 1 : 0) - (gamepad1.dpadRightWasPressed() ? 1 : 0);
        nectar.adjustSpeed(speedSteps);
        nectar.setHeadingDegrees(gamepad1.b ? 0 : nectar.getHeadingTargetDegrees() + turnSteps * HEADING_STEP_DEG);

        robot.collect(axis(gamepad1.left_trigger));
        robot.feedNectar(gamepad1.right_trigger > DEADBAND);
    }

    private static double axis(double value) {
        return Math.abs(value) < DEADBAND ? 0 : value;
    }
}
