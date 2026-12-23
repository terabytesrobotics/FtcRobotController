package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.TestSubsystem;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "Starter Bot")
public class TeleOp extends OpMode {
    private static final boolean POLLEN_FLYWHEEL_ENABLED = false;
    Robot robot;
    final double DEADBAND = 0.05;
    double rotation = 0;
//    TestSubsystem subsys;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
//        subsys = new TestSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        robot.update();

        double forward = applyDeadband(-gamepad1.left_stick_y);
        double strafe = applyDeadband(gamepad1.left_stick_x);
        double rotate = applyDeadband(gamepad1.right_stick_x);

        double fl = forward + strafe + rotate;
        double fr = forward - strafe - rotate;
        double bl = forward - strafe + rotate;
        double br = forward + strafe - rotate;

        double d = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1.0);
        double speed = 1;

        fl = speed * fl / d;
        fr = speed * fr / d;
        bl = speed * bl / d;
        br = speed * br / d;

        robot.drive.setDrivePowers(fl, fr, bl, br);

        double power = applyDeadband(gamepad1.right_trigger);

        robot.collector.setCenterPower(power);

        double tarX = 0.1;
        double tarY = 0.1;
        double dX = tarX - robot.getX();
        double dY = tarY - robot.getY();

        robot.pollenTurret.rotateTo(0, robot.telemetry);
        robot.nectarTurret.rotateTo(0, robot.telemetry);

//        double shootPower = applyDeadband(gamepad1.left_trigger);
        double ballMMPS = robot.pollenTurret.getMMPerSecond(robot.getX(), robot.getY());
        double pollenBallMMPS = POLLEN_FLYWHEEL_ENABLED ? ballMMPS : 0.0;
        double pollenPower = robot.pollenTurret.getPowerForSpeed(pollenBallMMPS);
        double nectarPower = robot.nectarTurret.getPowerForSpeed(ballMMPS);

        robot.pollenTurret.setShooterPower(pollenPower);
        robot.nectarTurret.setShooterPower(nectarPower);
        if (power != 0) {
            robot.sorter.setNectarKickerPower(.3);
            robot.sorter.setPollenKickerPower(.7);
        } else {
            robot.sorter.setPollenKickerPower(0);
            robot.sorter.setNectarKickerPower(0);
        }

        if (gamepad1.dpadRightWasPressed()) {
            rotation += 10;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            rotation -= 10;
        }

        robot.nectarTurret.rotateTo(rotation, robot.telemetry);

//        robot.pollenTurret.rotateTo(r, robot.telemetry);
        double pollenTargetRpm = robot.pollenTurret.getMotorRPMForSpeed(pollenBallMMPS);
        double nectarTargetRpm = robot.nectarTurret.getMotorRPMForSpeed(ballMMPS);
        robot.telemetry.reportShooterSpeed("Pollen / ", robot.pollenTurret, pollenTargetRpm,
                robot.pollenTurret.getShooterRPM(), pollenPower);
        robot.telemetry.reportShooterSpeed("Nectar / ", robot.nectarTurret, nectarTargetRpm,
                robot.nectarTurret.getShooterRPM(), nectarPower);
        robot.telemetry.addData("Graph: 100% speed reference", 1.0);
        robot.updateDashboard();
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < DEADBAND ? 0.0 : Range.clip(value, -1.0, 1.0);
    }
}
