package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.FileUtils;

import java.util.ArrayList;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "PollenTurretWheelTraining", group = "Calibration")
public class PollenTurretWheelTraining extends OpMode {
    Robot robot;
    final double POWER_STEP = .1;
    final double POWER_MIN = .4; // initial power
    double power = POWER_MIN - POWER_STEP;
    long lastPowerIncrement = 0;
    long lastQuery = 0;
    ArrayList<Double> powerResponses = new ArrayList<>();
    ArrayList<Double> powerCache = new ArrayList<>();

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.update();

        long now = System.currentTimeMillis();

        if (lastPowerIncrement + 8000 < now) {
            power += POWER_STEP;
            lastPowerIncrement = now;
            double avgPower = 0;
            for (double pwr : powerCache) {
                avgPower += pwr;
            }
            avgPower /= powerCache.size();
            if (!Double.isNaN(avgPower)) {
                robot.telemetry.addData("avg", avgPower);
                powerResponses.add(avgPower);
            }
            powerCache.clear();
        }

        // skips sampling first 2000ms of new power to prevent spinup from skewing our run data
        if (lastPowerIncrement + 2000 < now && lastQuery + 100 < now) {
            double currentPower = robot.pollenTurret.getShooterPower();
            lastQuery = now;
            powerCache.add(currentPower);
        }

        if (power > 1) {
            if (!powerResponses.isEmpty()) {
                robot.pollenTurret.setShooterPower(0);

                Gson gson = new GsonBuilder().setPrettyPrinting().create();

                String json = gson.toJson(powerResponses);

                FileUtils.writeFile("pollenTurretWheelData.json", json);
                robot.telemetry.addLine(FileUtils.readFile("pollenTurretWheelData.json"));

                powerResponses.clear();
            }
            requestOpModeStop();
        } else {
            robot.pollenTurret.setShooterPower(power);
        }

        robot.telemetry.addData("power", power);
        robot.telemetry.addData("increment", System.currentTimeMillis() - lastPowerIncrement);

        robot.updateDashboard();
    }
}
