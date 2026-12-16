package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "PollenTurretWheelTraining", group = "Calibration")
public class PollenTurretWheelTraining extends OpMode {
    Robot robot;
    final double STEP = .1;
    final double MIN = .3; // 30% power
    double power = MIN;
    long lastIncrement = 0;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.update();

        if (lastIncrement + 8000 < System.currentTimeMillis()) {
            power += STEP;
            lastIncrement = System.currentTimeMillis();
        }



        if (power >= 1) {
            requestOpModeStop();
        } else {
            robot.pollenTurret.setShooterPower(power);
        }

        robot.telemetry.addData("power", power);

        robot.updateDashboard();
    }
}
