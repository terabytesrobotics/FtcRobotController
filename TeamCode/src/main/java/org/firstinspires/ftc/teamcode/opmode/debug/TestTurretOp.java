package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "TurretTest", group = "Debug")
public class TestTurretOp extends OpMode {
    Robot robot;
    private double pollenShooterPower = 0;
    private double nectarShooterPower = 0;
    private double collectorPower = .35;
    private double pollenKickerPower = 0;
    private double nectarKickerPower = 0;
    private double targetRot = 0;
    private boolean pollenShooterEnabled = false;
    private boolean nectarShooterEnabled = false;
    private boolean pollenKickerEnabled = false;
    private boolean nectarKickerEnabled = false;
    private boolean collectorEnabled = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.update();

        if (gamepad1.yWasPressed()) {
            pollenShooterEnabled = !pollenShooterEnabled;
        }
        if (gamepad1.xWasPressed()) {
            pollenKickerEnabled = !pollenKickerEnabled;
        }
        if (gamepad2.yWasPressed()) {
            nectarShooterEnabled = !nectarShooterEnabled;
        }
        if (gamepad2.xWasPressed()) {
            nectarKickerEnabled = !nectarKickerEnabled;
        }
        if (gamepad2.aWasPressed()) {
            collectorEnabled = !collectorEnabled;
        }

        if (pollenShooterEnabled) {
            robot.pollenTurret.setShooterPower(pollenShooterPower);
        } else {
            robot.pollenTurret.setShooterPower(0);
        }

        if (nectarShooterEnabled) {
            robot.nectarTurret.setShooterPower(nectarShooterPower);
        } else {
            robot.nectarTurret.setShooterPower(0);
        }

        if (pollenKickerEnabled) {
            robot.sorter.setPollenKickerPower(pollenKickerPower);
        } else {
            robot.sorter.setPollenKickerPower(0);
        }

        if (nectarKickerEnabled) {
            robot.sorter.setNectarKickerPower(nectarKickerPower);
        } else {
            robot.sorter.setNectarKickerPower(0);
        }

        if (collectorEnabled) {
            robot.collector.setCenterPower(collectorPower);
        } else {
            robot.collector.setCenterPower(0);
        }

//        if (gamepad1.dpadUpWasPressed()) {
//            pollenShooterPower += .05;
//        }
//        if (gamepad1.dpadDownWasPressed()) {
//            pollenShooterPower -= .05;
//        }

        if (gamepad2.dpadUpWasPressed()) {
            nectarShooterPower += .05;
        }
        if (gamepad2.dpadDownWasPressed()) {
            nectarShooterPower -= .05;
        }

        if (gamepad1.dpadUpWasPressed()) {
            collectorPower += .05;
        }
        if (gamepad1.dpadDownWasPressed()) {
            collectorPower -= .05;
        }

//        if (gamepad1.dpadRightWasPressed()) {
//            targetRot += 10;
//        }
//        if (gamepad1.dpadLeftWasPressed()) {
//            targetRot -= 10;
//        }
        if (gamepad1.dpadRightWasPressed()) {
            pollenKickerPower += .05;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            pollenKickerPower -= .05;
        }

        if (gamepad2.dpadRightWasPressed()) {
            nectarKickerPower += .05;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            nectarKickerPower -= .05;
        }

        if (pollenShooterPower < 0) {
            pollenShooterPower = 0;
        }
        if (pollenShooterPower > 1) {
            pollenShooterPower = 1;
        }

        if (targetRot > 100) {
            targetRot = 100;
        }
        if (targetRot < -100) {
            targetRot = -100;
        }

        if (pollenKickerPower < 0) {
            pollenKickerPower = 0;
        }
        if (pollenKickerPower > 1) {
            pollenKickerPower = 1;
        }

        robot.pollenTurret.rotateTo(targetRot, robot.telemetry);
        robot.nectarTurret.rotateTo(targetRot, robot.telemetry);

        robot.telemetry.addData("pollen shooter enabled", pollenShooterEnabled);
        robot.telemetry.addData("pollen shooter power", pollenShooterPower);
        robot.telemetry.addData("nectar shooter enabled", nectarShooterEnabled);
        robot.telemetry.addData("nectar shooter power", nectarShooterPower);
        robot.telemetry.addData("pollen kicker enabled", pollenKickerEnabled);
        robot.telemetry.addData("pollen kicker power", pollenKickerPower);
        robot.telemetry.addData("nectar kicker enabled", nectarKickerEnabled);
        robot.telemetry.addData("nectar kicker power", nectarKickerPower);
        robot.telemetry.addData("collector enabled", collectorEnabled);
        robot.telemetry.addData("collector power", collectorPower);
        robot.telemetry.addData("rot", targetRot);
        robot.telemetry.addData("pollen rpm", robot.pollenTurret.getShooterRPM());
        robot.telemetry.addData("nectar rpm", robot.nectarTurret.getShooterRPM());
        robot.telemetry.addData("pollen flywheel rpm", robot.pollenTurret.getFlywheelRPM());
        robot.telemetry.addData("nectar flywheel rpm", robot.nectarTurret.getFlywheelRPM());

        robot.updateDashboard();
    }
}
