package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;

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

//        double ballMMPS = robot.pollenTurret.getMMPerSecond(5.5 * 12 * Constants.IN_TO_MM, 5.5 * 12 * Constants.IN_TO_MM);
        double ballMMPS = robot.pollenTurret.getMMPerSecond(robot.getX(), robot.getY());
        double motorRPM = robot.pollenTurret.getMotorRPMForSpeed(ballMMPS);
        double power = robot.pollenTurret.getPowerForSpeed(ballMMPS);
        robot.pollenTurret.setShooterPower(power);

        robot.updateDashboard();

        robot.telemetry.addData("ball mmps", ballMMPS);
        robot.telemetry.addData("Motor target RPM", motorRPM);
        robot.telemetry.addData("power", power);
    }
}
