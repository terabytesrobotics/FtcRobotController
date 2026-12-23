package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterCalibration;
import org.firstinspires.ftc.teamcode.subsystem.Turret;

@TeleOp(name = "ShooterRPMCalibration", group = "Calibration")
public class ShooterRPMCalibration extends OpMode {
    private final ShooterCalibration curve = new ShooterCalibration();
    private final ElapsedTime timer = new ElapsedTime();
    private Robot robot;
    private boolean pollen = true;
    private Turret turret;
    private int step;
    private int samples;
    private double rpmSum;
    private String result;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) pollen = true;
        if (gamepad1.dpad_right) pollen = false;
        telemetry.addData("GP1 left: Pollen / right: Nectar", pollen ? "Pollen" : "Nectar");
        telemetry.addLine("START spins selected shooter 30-90%. Empty and guard it first.");
        telemetry.update();
    }

    @Override
    public void start() {
        turret = pollen ? robot.pollenTurret : robot.nectarTurret;
        startStep();
    }

    private void startStep() {
        samples = 0;
        rpmSum = 0;
        turret.setShooterPower(ShooterCalibration.duty(step));
        timer.reset();
    }

    @Override
    public void loop() {
        robot.update();
        robot.telemetry.addData("Training", pollen ? "Pollen" : "Nectar");
        if (result == null) {
            double seconds = timer.seconds();
            double rpm = turret.getShooterRPM();
            robot.telemetry.addData("Duty command (0-1)", ShooterCalibration.duty(step));
            robot.telemetry.addData("Gearbox output (RPM)", rpm);
            if (!Double.isFinite(rpm) || (seconds >= 5 && rpm <= 0)) {
                finish("Invalid encoder RPM");
            } else if (seconds >= 5) {
                rpmSum += rpm;
                samples++;
                robot.telemetry.addData("Sample mean (RPM)", rpmSum / samples);
                if (seconds >= 8) {
                    if (samples < 10 || !curve.record(step, rpmSum / samples)) {
                        finish("Too few samples or RPM did not increase");
                    } else if (++step == ShooterCalibration.STEPS) {
                        finish(null);
                    } else {
                        startStep();
                    }
                }
            }
        }
        if (result != null) robot.telemetry.addData("Result", result);
        robot.updateDashboard();
    }

    private void finish(String error) {
        turret.setShooterPower(0);
        if (error != null) {
            result = "Not saved: " + error;
            return;
        }
        String key = pollen ? ShooterCalibration.POLLEN : ShooterCalibration.NECTAR;
        boolean saved = hardwareMap.appContext.getSharedPreferences(ShooterCalibration.STORE, 0)
                .edit().putString(key, curve.encode()).commit();
        result = saved ? "Saved. Stop and initialize TurretPIDControl." : "Storage write failed";
    }

    @Override
    public void stop() {
        if (turret != null) turret.setShooterPower(0);
    }
}
