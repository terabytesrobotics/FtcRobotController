package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.PIDController;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TurretPIDControl", group = "Debug")
public class TurretPIDControlOp extends OpMode {
    Robot robot;
    double targetPower = 0;
    PIDController controller = new PIDController(.5, 0, 0);

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.update();

        if (gamepad1.dpadLeftWasPressed()) {
            targetPower -= .05;
        }
        if (gamepad1.dpadRightWasPressed()) {
            targetPower += .05;
        }

        if (gamepad1.dpadUpWasPressed()) {
            controller.kP *= 1.1;
        }
        if (gamepad1.dpadDownWasPressed()) {
            controller.kP /= 1.1;
        }

        double controllerDt = Range.clip(robot.updateDTSeconds, 1e-4, .1);
        double pidPower = controller.calculate(targetPower, robot.pollenTurret.getShooterPower(), controllerDt);

        robot.pollenTurret.setShooterPower(pidPower);

        robot.telemetry.addData("target power", targetPower);
        robot.telemetry.addData("current power", robot.pollenTurret.getShooterPower());
        robot.telemetry.addData("power", pidPower);
        robot.telemetry.addData("p term", controller.kP);

        robot.updateDashboard();
    }
}
