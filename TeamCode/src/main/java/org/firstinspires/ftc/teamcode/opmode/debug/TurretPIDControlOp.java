package org.firstinspires.ftc.teamcode.opmode.debug;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.util.PIDController;

import java.util.Locale;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TurretPIDControl", group = "Debug")
public class TurretPIDControlOp extends OpMode {
    Robot robot;
    // Gearbox RPM target and step, duty per RPM, holding duty. Both wheels start at 2835 RPM.
    private final ShooterControl pollen = new ShooterControl(2835.0, 25.0, .010, .65);
    private final ShooterControl nectar = new ShooterControl(1620 * 0.7, 10.0, .025, .65);
    private static final double DUTY_STEP = 0.05;
    private static final double DRIVE_DEADBAND = 0.05;
    // goBILDA 5203-2402-0003 at 12 V. Reference only, not a continuous current limit.
    private static final double STALL_CURRENT_AMPS_12V = 9.2;
    private static final long CURRENT_SAMPLE_NS = 50_000_000L;
    private long lastCurrentSampleNs;
    private boolean currentSampled;
    // Display anchors for a loaded 12 V pack, not calibrated state-of-charge endpoints.
    private static final double BATTERY_LOW_V = 11.0;
    private static final double BATTERY_HIGH_V = 13.5;
    private VoltageSensor batterySensor;
    private double filteredBatteryVolts = Double.NaN;
    private boolean collectorEnabled;
    private int collectorPercent = 65;

    private static final class ShooterControl {
        final PIDController controller;
        final double rpmStep;
        double currentAmps;
        double targetRpm;
        double holdDuty;
        double kickerDutySetting;
        boolean enabled;
        boolean kickerEnabled;

        ShooterControl(double targetRpm, double rpmStep, double kP, double holdDuty) {
            this.targetRpm = targetRpm;
            this.rpmStep = rpmStep;
            this.holdDuty = holdDuty;
            controller = new PIDController(kP, 0.0, 0.0);
        }
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, telemetry);
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batterySensor = sensor;
            break;
        }
    }

    @Override
    public void loop() {
        robot.update();
        updateShooterControls(gamepad1, pollen);
        updateShooterControls(gamepad2, nectar);
        if (gamepad2.aWasPressed()) collectorEnabled = !collectorEnabled;
        updateDrive();

        double controllerDt = Range.clip(robot.updateDTSeconds, 1e-4, .1);
        updateShooter(robot.pollenTurret, pollen, controllerDt, "Pollen / ");
        updateShooter(robot.nectarTurret, nectar, controllerDt, "Nectar / ");
        applyAuxiliaryOutputs();
        // Read both ports after issuing commands; avoid two extra hub reads every loop.
        long now = System.nanoTime();
        if (!currentSampled || now - lastCurrentSampleNs >= CURRENT_SAMPLE_NS) {
            pollen.currentAmps = robot.pollenTurret.getShooterCurrentAmps();
            nectar.currentAmps = robot.nectarTurret.getShooterCurrentAmps();
            if (batterySensor != null) {
                double volts = batterySensor.getVoltage();
                if (Double.isFinite(volts) && volts > 0.0) {
                    // Two-second smoothing reduces brief voltage dips during recovery.
                    double alpha = 1.0 - Math.exp(-(now - lastCurrentSampleNs) / 2.0e9);
                    filteredBatteryVolts = Double.isFinite(filteredBatteryVolts)
                            ? filteredBatteryVolts + alpha * (volts - filteredBatteryVolts) : volts;
                } else {
                    filteredBatteryVolts = Double.NaN;
                }
            }
            lastCurrentSampleNs = now;
            currentSampled = true;
        }
        reportCurrent("Pollen / ", pollen.currentAmps);
        reportCurrent("Nectar / ", nectar.currentAmps);
        robot.telemetry.addData("Graph: 100% speed reference", 1.0);
        if (Double.isFinite(filteredBatteryVolts)) {
            double batteryLevel = (filteredBatteryVolts - BATTERY_LOW_V)
                    / (BATTERY_HIGH_V - BATTERY_LOW_V);
            robot.telemetry.addData("Battery / Voltage estimate (0-1)", Range.clip(batteryLevel, 0.0, 1.0));
        }
        robot.updateDashboard();
    }

    private void reportCurrent(String label, double amps) {
        robot.telemetry.addData(label + "Motor current (A)", amps);
        robot.telemetry.addData(label + "Graph: current / stall (0-1)",
                Range.clip(amps / STALL_CURRENT_AMPS_12V, 0.0, 1.0));
    }

    private void updateShooter(Turret turret, ShooterControl shooter, double dt, String label) {
        double currentRpm = turret.getShooterRPM();
        boolean hasSetpoint = shooter.targetRpm > 0.0;
        boolean shooterActive = shooter.enabled && hasSetpoint && Double.isFinite(currentRpm);
        double pidPower = 0.0;
        if (shooterActive) {
            pidPower = shooter.controller.calculate(shooter.targetRpm, currentRpm, dt);
        } else {
            shooter.controller.reset();
        }
        double feedforwardDuty = shooterActive ? shooter.holdDuty : 0.0;
        double commandedPower = Range.clip(feedforwardDuty + pidPower, 0.0, 1.0);
        turret.setShooterPower(commandedPower);

        double speedRatio = hasSetpoint ? currentRpm / shooter.targetRpm : 0.0;
        robot.telemetry.addData(label + "Graph: velocity / setpoint (0-1)",
                Range.clip(speedRatio, 0.0, 1.0));
        robot.telemetry.addData(label + "Graph: motor duty command (0-1)", commandedPower);
        robot.telemetry.addData(label + "Velocity / setpoint (unclipped)", speedRatio);
        robot.telemetry.addData(label + "Flywheel surface target (ft/s)",
                turret.flywheelSurfaceFeetPerSecond(shooter.targetRpm));
        robot.telemetry.addData(label + "Flywheel surface estimate (ft/s)",
                turret.flywheelSurfaceFeetPerSecond(currentRpm));
        // Dashboard graphs values that start with a number. Keep settings as readable text.
        robot.telemetry.addData(label + "Shooter", String.format(Locale.US,
                "%s | kP %.5g duty/RPM | hold %.0f%% | step %.3f ft/s",
                shooter.enabled ? "On" : "Off", shooter.controller.kP, shooter.holdDuty * 100,
                turret.flywheelSurfaceFeetPerSecond(shooter.rpmStep)));
        robot.telemetry.addData(label + "P correction (duty)", pidPower);
    }

    private void updateShooterControls(Gamepad gamepad, ShooterControl shooter) {
        if (gamepad.yWasPressed()) shooter.enabled = !shooter.enabled;
        if (gamepad.xWasPressed()) shooter.kickerEnabled = !shooter.kickerEnabled;

        int horizontal = (gamepad.dpadRightWasPressed() ? 1 : 0)
                - (gamepad.dpadLeftWasPressed() ? 1 : 0);
        int vertical = (gamepad.dpadUpWasPressed() ? 1 : 0)
                - (gamepad.dpadDownWasPressed() ? 1 : 0);
        if (gamepad == gamepad2 && gamepad.right_bumper) {
            // Reserve this chord for the collector so tuning nectar is unaffected.
            collectorPercent = Range.clip(collectorPercent + 5 * vertical, 0, 100);
        } else if (gamepad.left_bumper) {
            shooter.kickerDutySetting = adjustDuty(shooter.kickerDutySetting, horizontal * DUTY_STEP);
            shooter.holdDuty = adjustDuty(shooter.holdDuty, vertical * DUTY_STEP);
        } else {
            shooter.targetRpm = Math.max(0.0, shooter.targetRpm + horizontal * shooter.rpmStep);
            shooter.controller.kP *= Math.pow(1.1, vertical);
        }
    }

    private void applyAuxiliaryOutputs() {
        double pollenKickerDuty = pollen.kickerEnabled ? pollen.kickerDutySetting : 0.0;
        double nectarKickerDuty = nectar.kickerEnabled ? nectar.kickerDutySetting : 0.0;
        double collectorDuty = collectorEnabled ? collectorPercent / 100.0 : 0.0;
        robot.sorter.setPollenKickerPower(pollenKickerDuty);
        robot.sorter.setNectarKickerPower(nectarKickerDuty);
        robot.collector.setCenterPower(collectorDuty);
        robot.pollenTurret.rotateTo(0.0, null);
        robot.nectarTurret.rotateTo(0.0, null);

        robot.telemetry.addData("Pollen / Kicker", dutyStatus(pollen.kickerEnabled, pollen.kickerDutySetting));
        robot.telemetry.addData("Pollen / Kicker duty command (0-1)", pollenKickerDuty);
        robot.telemetry.addData("Nectar / Kicker", dutyStatus(nectar.kickerEnabled, nectar.kickerDutySetting));
        robot.telemetry.addData("Nectar / Kicker duty command (0-1)", nectarKickerDuty);
        robot.telemetry.addData("Collector / Setting", dutyStatus(collectorEnabled, collectorPercent / 100.0));
        robot.telemetry.addData("Collector / Duty command (0-1)", collectorDuty);
    }

    private static String dutyStatus(boolean enabled, double setting) {
        return (enabled ? "On" : "Off") + " | set " + Math.round(setting * 100) + "%";
    }

    private void updateDrive() {
        // Hold RB to drive; releasing it stops the chassis for bench testing.
        if (!gamepad1.right_bumper) {
            robot.drive.stop();
            return;
        }
        double forward = applyDeadband(-gamepad1.left_stick_y);
        double left = applyDeadband(-gamepad1.left_stick_x);
        double counterclockwise = applyDeadband(-gamepad1.right_stick_x);
        robot.driveRobotRelative(new DriveSignal(forward, left, counterclockwise));
    }

    private static double adjustDuty(double setting, double step) {
        return Range.clip(setting + step, 0.0, 1.0);
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) < DRIVE_DEADBAND ? 0.0 : value;
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.pollenTurret.setShooterPower(0.0);
            robot.nectarTurret.setShooterPower(0.0);
            robot.sorter.setPollenKickerPower(0.0);
            robot.sorter.setNectarKickerPower(0.0);
            robot.collector.setCenterPower(0.0);
            robot.drive.stop();
        }
    }
}
