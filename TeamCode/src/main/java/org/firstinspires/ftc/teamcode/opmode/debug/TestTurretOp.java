package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "TurretTest", group = "Debug")
public class TestTurretOp extends OpMode {
    Robot robot;
    private double pollenShooterPower = 0;
    private double nectarShooterPower = 0;
    private double collectorPower = .45;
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

        if (gamepad1.dpadUpWasPressed()) {
            pollenShooterPower += .05;
        }
        if (gamepad1.dpadDownWasPressed()) {
            pollenShooterPower -= .05;
        }

//        if (gamepad1.dpadUpWasPressed()) {
//            collectorPower += .05;
//        }
//        if (gamepad1.dpadDownWasPressed()) {
//            collectorPower -= .05;
//        }

        if (gamepad2.dpadUpWasPressed()) {
            nectarShooterPower += .05;
        }
        if (gamepad2.dpadDownWasPressed()) {
            nectarShooterPower -= .05;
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

        pollenShooterPower = Range.clip(pollenShooterPower, 0.0, 1.0);
        nectarShooterPower = Range.clip(nectarShooterPower, 0.0, 1.0);
        pollenKickerPower = Range.clip(pollenKickerPower, 0.0, 1.0);
        nectarKickerPower = Range.clip(nectarKickerPower, 0.0, 1.0);

        if (targetRot > 100) {
            targetRot = 100;
        }
        if (targetRot < -100) {
            targetRot = -100;
        }

        double pollenShooterDuty = pollenShooterEnabled ? pollenShooterPower : 0.0;
        double nectarShooterDuty = nectarShooterEnabled ? nectarShooterPower : 0.0;
        double pollenKickerDuty = pollenKickerEnabled ? pollenKickerPower : 0.0;
        double nectarKickerDuty = nectarKickerEnabled ? nectarKickerPower : 0.0;
        double collectorDuty = collectorEnabled ? collectorPower : 0.0;
        robot.pollenTurret.setShooterPower(pollenShooterDuty);
        robot.nectarTurret.setShooterPower(nectarShooterDuty);
        robot.sorter.setPollenKickerPower(pollenKickerDuty);
        robot.sorter.setNectarKickerPower(nectarKickerDuty);
        robot.collector.setCenterPower(collectorDuty);

        robot.pollenTurret.rotateTo(targetRot, robot.telemetry);
        robot.nectarTurret.rotateTo(targetRot, robot.telemetry);

        robot.telemetry.addData("pollen shooter enabled", pollenShooterEnabled);
        robot.telemetry.addData("Pollen shooter duty setting", pollenShooterPower);
        robot.telemetry.addData("Pollen shooter duty command (0-1)", pollenShooterDuty);
        robot.telemetry.addData("nectar shooter enabled", nectarShooterEnabled);
        robot.telemetry.addData("Nectar shooter duty setting", nectarShooterPower);
        robot.telemetry.addData("Nectar shooter duty command (0-1)", nectarShooterDuty);
        robot.telemetry.addData("pollen kicker enabled", pollenKickerEnabled);
        robot.telemetry.addData("Pollen kicker duty setting", pollenKickerPower);
        robot.telemetry.addData("Pollen kicker duty command (0-1)", pollenKickerDuty);
        robot.telemetry.addData("nectar kicker enabled", nectarKickerEnabled);
        robot.telemetry.addData("Nectar kicker duty setting", nectarKickerPower);
        robot.telemetry.addData("Nectar kicker duty command (0-1)", nectarKickerDuty);
        robot.telemetry.addData("collector enabled", collectorEnabled);
        robot.telemetry.addData("Collector duty command (0-1)", collectorDuty);
        robot.telemetry.addData("Turret rotation target (deg)", targetRot);
        robot.telemetry.addData("Pollen gearbox output (RPM)", robot.pollenTurret.getShooterRPM());
        robot.telemetry.addData("Nectar gearbox output (RPM)", robot.nectarTurret.getShooterRPM());
        robot.telemetry.addData("Pollen flywheel estimate (RPM)", robot.pollenTurret.getFlywheelRPM());
        robot.telemetry.addData("Nectar flywheel estimate (RPM)", robot.nectarTurret.getFlywheelRPM());

        robot.updateDashboard();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.pollenTurret.setShooterPower(0.0);
            robot.nectarTurret.setShooterPower(0.0);
            robot.sorter.setPollenKickerPower(0.0);
            robot.sorter.setNectarKickerPower(0.0);
            robot.collector.setCenterPower(0.0);
        }
    }
}
