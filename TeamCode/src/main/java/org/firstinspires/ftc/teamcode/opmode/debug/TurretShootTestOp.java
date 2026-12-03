package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "TurretShootTest", group = "Debug")
public class TurretShootTestOp extends OpMode {
    Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.update();

        double ballMMPS = robot.pollenTurret.getMMPerSecond(robot.getX(), robot.getY());
        double speed = robot.pollenTurret.getPowerForSpeed(ballMMPS);

        robot.pollenTurret.setShooterPower(speed);

        robot.updateDashboard();
    }
}
