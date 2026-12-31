package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.opmode.ShooterControls;
import org.firstinspires.ftc.teamcode.subsystem.PollenBar;

abstract class BioBuzzTeleOp extends BioBuzzOpMode {
    private final ShooterControls shooters = ShooterControls.forMatch();
    private PollenBar bar;

    BioBuzzTeleOp(Alliance alliance) {
        super(alliance);
    }

    @Override protected void initializeFieldPose() {
        robot.reportHives();
        if (bar == null) bar = new PollenBar(hardwareMap);
        robot.telemetry.addData("Pollen bar", !bar.available() ? "Check shooterRot1 on Control Hub 1"
                : String.format("UP %.3f at START | hold B for DOWN %.3f", bar.up(), bar.down()));
    }

    @Override public void start() {
        if (bar == null) bar = new PollenBar(hardwareMap);
        shooters.start(gamepad1);
    }

    @Override protected final void updateCommands() {
        DriveSignal drive = robot.fieldDriverSignal(gamepad1);
        robot.driveRobotRelative(drive);
        // A missing heading can zero the drive request even when the driver is pushing a stick.
        recoveryControls(DriveSignal.sticksNeutral(gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x));

        shooters.aim(robot, gamepad1);
        shooters.update(robot, gamepad1);
        shooters.report(robot);
        robot.reportHives();
        robot.telemetry.addData("Pollen bar", bar.drive(gamepad1.b));
    }

}
