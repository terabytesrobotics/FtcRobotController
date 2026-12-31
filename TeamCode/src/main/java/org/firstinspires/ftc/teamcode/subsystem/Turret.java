package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.DashboardTelemetryWrapper;
import org.firstinspires.ftc.teamcode.training.ShotCurve;

public class Turret {
    private static final double HEADING_LIMIT_DEG = 75;
    private static final double SERVO_TRAVEL_DEG = 350;
    private static final double TURRET_DEG_PER_SERVO_DEG = 1.16;
    private FlywheelVelocity velocity;
    private boolean enabled;
    private boolean headingRequested;
    private double targetRpm, rpmStep, headingDeg;
    private double requestedHeadingDeg;
    private double measuredRpm, correction, feedforward, command;
    private boolean rpmSampled;
    private ShotCurve shotCurve;
    private double appliedRpm, explorationFps;
    private boolean learned, allowTrainingSeed, provisional;
    private boolean theoretical;

    public void configureVelocity(FlywheelVelocity controller) {
        targetRpm = appliedRpm = FlywheelVelocity.REFERENCE_RPM;
        rpmStep = FlywheelVelocity.STEP_RPM;
        velocity = controller;
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public boolean isEnabled() { return enabled; }

    public void setTargetRPM(double rpm) {
        targetRpm = Double.isFinite(rpm) ? Range.clip(rpm, 0, motorMaxRpm) : 0;
    }

    public void adjustSpeed(int steps) {
        setTargetRPM(targetRpm + steps * rpmStep);
    }

    public void setManualSurfaceSpeed(double fps) {
        setSurfaceSpeed(fps, false);
    }

    public void setSurfaceSpeed(double fps, boolean fromTheory) {
        useShotCurve(null);
        theoretical = fromTheory;
        learned = provisional = false;
        setTargetRPM(fps / flywheelSurfaceFeetPerSecond(1));
        appliedRpm = targetRpm;
    }

    public void useShotCurve(ShotCurve curve) {
        shotCurve = curve;
        allowTrainingSeed = false;
    }

    public void useTrainingCurve(ShotCurve curve) {
        shotCurve = curve;
        allowTrainingSeed = true;
    }

    public void setExplorationFps(double fps) { explorationFps = fps; }

    public void selectShotSpeed(double rangeIn, double aimErrorDeg) {
        boolean wasProvisional = provisional;
        double baseline = shotCurve == null ? Double.NaN : shotCurve.predict(rangeIn);
        provisional = allowTrainingSeed && shotCurve != null && !Double.isFinite(baseline);
        if (provisional) baseline = shotCurve.trainingBaseline(rangeIn);
        double rpm = ShotCurve.rpmForBaseline(baseline, aimErrorDeg, explorationFps,
                flywheelSurfaceFeetPerSecond(1.0), motorMaxRpm);
        // Pose jitter must not continuously reset the shot detector and hold filter.
        // Never delay fallback or keep a competition target outside its supported span.
        if (learned && provisional == wasProvisional && Math.abs(rpm-appliedRpm) < 3
                && (provisional || shotCurve.at(rangeIn).contains(flywheelSurfaceFeetPerSecond(appliedRpm))))
            return;
        learned = Double.isFinite(rpm);
        appliedRpm = learned ? rpm : targetRpm;
    }

    public double targetRPM() { return appliedRpm; }
    public double measuredRPM() { return measuredRpm; }
    public double commandedDuty() { return command; }
    public boolean usingLearnedSpeed() { return learned; }
    public double explorationFps() { return explorationFps; }

    public void setHeadingDegrees(double degrees) {
        if (!Double.isFinite(degrees)) return;
        headingRequested = true;
        requestedHeadingDeg = degrees;
        headingDeg = limitedHeading(degrees);
    }

    public static double limitedHeading(double degrees) {
        return Range.clip(degrees, -HEADING_LIMIT_DEG, HEADING_LIMIT_DEG);
    }

    public double getHeadingTargetDegrees() { return headingDeg; }
    public Double headingCommandOrNull() { return headingRequested ? headingDeg : null; }

    // Positive heading is CCW in R. Speed is gearbox output RPM, before the chain.
    // Auto needs this loop's encoder reading before deciding whether to feed.
    public double sampleRPM() {
        measuredRpm = getShooterRPM();
        rpmSampled = true;
        return measuredRpm;
    }

    public void updateControls(double dtSeconds) {
        if (!rpmSampled) sampleRPM();
        rpmSampled = false;
        if (!learned) appliedRpm = targetRpm;
        if (velocity != null) {
            command = velocity.update(enabled ? appliedRpm : 0, measuredRpm, dtSeconds);
            feedforward = velocity.feedforward;
            correction = velocity.correction;
        } else {
            command = feedforward = correction = 0;
        }
        setShooterPower(command);
        if (headingRequested) rotateTo(headingDeg, null);
    }

    public void report(DashboardTelemetryWrapper telemetry, String label) {
        telemetry.addData(label + "Shooter", (enabled ? "On" : "Off")
                + (velocity != null && velocity.calibrated() ? " | calibrated" : " | fallback"));
        if (headingRequested) {
            telemetry.addData(label + "Required heading (deg)", requestedHeadingDeg);
            telemetry.addData(label + "Commanded heading (deg)", headingDeg);
        }
        telemetry.addData(label + "Speed source", theoretical ? "Ideal ball + trim" : !learned ? "Direct target" :
                provisional ? "Provisional training seed" : "Shot band");
        telemetry.reportShooterSpeed(label, this, appliedRpm, measuredRpm, command);
        if (velocity != null) {
            telemetry.addData(label + "Feedback (ft/s)", flywheelSurfaceFeetPerSecond(velocity.feedbackRpm));
            telemetry.addData(label + "Regulation", velocity.invalidSettings ? "Invalid tuning - off" :
                    !enabled || appliedRpm <= 0 ? "Off" : !Double.isFinite(measuredRpm) ? "Invalid RPM - off" :
                    velocity.holding ? "Filtered hold" : "Raw recovery");
        }
        telemetry.addData(label + "Feedforward duty (0-1)", feedforward);
        telemetry.addData(label + "P correction (duty)", correction);
        if (velocity instanceof PollenVelocity) {
            PollenVelocity pollen = (PollenVelocity) velocity;
            telemetry.addData(label + "I correction (duty)", pollen.integralDuty);
            telemetry.addData(label + "Voltage multiplier", pollen.voltageScale);
        }
    }

    public void stop() {
        enabled = false;
        if (velocity != null) velocity.reset();
        command = feedforward = correction = 0;
        setShooterPower(0);
    }

    private Servo rotationServo;
    private DcMotorEx shooterMotor;

    private final double xT = 0;
    private final double yT = 0;
    private final double zT = 0;
    private final double z0 = 0;
    private final double THETA = 60;

    private final double SHOOTING_WHEEL_DIAMETER = 96;
    private final double SHOOTING_WHEEL_RADIUS = SHOOTING_WHEEL_DIAMETER / 2;

    private final double motorMaxRpm;
    private final double motorTicksPerRev;
    private final double flywheelRevsPerMotorOutputRev;
    private final double TRANSFER_COEFFICIENT = 1;

    public Turret(HardwareMap hardwareMap, String rotationName, String shooterName,
                  double motorMaxRpm, double motorTicksPerRev,
                  double flywheelRevsPerMotorOutputRev) {
        this.motorMaxRpm = motorMaxRpm;
        this.motorTicksPerRev = motorTicksPerRev;
        this.flywheelRevsPerMotorOutputRev = flywheelRevsPerMotorOutputRev;
        rotationServo = hardwareMap.get(Servo.class, rotationName);
        shooterMotor = hardwareMap.get(DcMotorEx.class, shooterName);

        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        MotorConfigurationType motorType = shooterMotor.getMotorType().clone();

        motorType.setTicksPerRev(motorTicksPerRev);
        motorType.setMaxRPM(motorMaxRpm);

        shooterMotor.setMotorType(motorType);
        // Our velocity loop reads the encoder and commands duty directly.
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // Positive turret yaw (CCW in R) requires decreasing servo position on both mounts.
    public static double servoPositionForHeading(double headingDeg) {
        double servoDeg = -limitedHeading(headingDeg) / TURRET_DEG_PER_SERVO_DEG;
        return Range.clip(0.5 + servoDeg / SERVO_TRAVEL_DEG, 0.05, 0.95);
    }

    public boolean rotateTo(double deg, Telemetry t) {
        if (!Double.isFinite(deg)) return false;
        double pwm = servoPositionForHeading(deg);
        rotationServo.setPosition(pwm);

        if (t != null) {
            t.addData("target turret angle", limitedHeading(deg));
            t.addData("servo angle", (pwm - 0.5) * SERVO_TRAVEL_DEG);
            t.addData("pwm", pwm);
        }

        return true;
    }

    public double getMMPerSecond(double x, double y) {
        double distance = Math.hypot(xT - x, yT - y);
        return idealBallMMPS(distance, zT - z0, THETA);
    }

    public static double idealBallMMPS(double distance, double heightDifference, double angleDeg) {
        double gravityMMPS2 = Constants.GRAVITY * 1000.0;
        double thetaRad = Math.toRadians(angleDeg);
        double denominator = 2 * Math.pow(Math.cos(thetaRad), 2)
                * (Math.tan(thetaRad) * distance - heightDifference);

        if (distance <= 0 || denominator <= 0) return 0.0;
        return Math.sqrt(gravityMMPS2 * distance * distance / denominator);
    }

    public double getMotorRPMForSpeed(double vBall) {
        double vWheel = vBall / TRANSFER_COEFFICIENT;
        double wheelRPM = (vWheel * 60.0) / (2.0 * Math.PI * SHOOTING_WHEEL_RADIUS);

        return wheelRPM / flywheelRevsPerMotorOutputRev;
    }

    public double getPowerForSpeed(double vBall) {
        double targetMotorRPM = getMotorRPMForSpeed(vBall);

        return Math.max(0, Math.min(targetMotorRPM / motorMaxRpm, 1));
    }

    public boolean setShooterPower(double power) {
        shooterMotor.setPower(Math.max(0, Math.min(power, 1)));

        return true;
    }

    public void setShooterDirection(DcMotorSimple.Direction direction) {
        shooterMotor.setDirection(direction);
    }

    public void setShooterRPM(double rpm) {
        shooterMotor.setVelocity(rpm * motorTicksPerRev / 60.0);
    }

    public double getShooterRPM() {
        return shooterMotor.getVelocity(AngleUnit.DEGREES) * (60.0 / 360.0);
    }

    public double getShooterCurrentAmps() {
        return shooterMotor.getCurrent(CurrentUnit.AMPS);
    }

    public double getShooterPower() {
        return getShooterRPM() / motorMaxRpm;
    }

    public double getFlywheelRPM() {
        return getShooterRPM() * flywheelRevsPerMotorOutputRev;
    }

    // Nominal wheel surface speed, not measured ball exit velocity.
    public double flywheelSurfaceFeetPerSecond(double gearboxOutputRpm) {
        double wheelRevsPerSecond = gearboxOutputRpm * flywheelRevsPerMotorOutputRev / 60.0;
        double circumferenceFeet = Math.PI * SHOOTING_WHEEL_DIAMETER / 304.8;
        return wheelRevsPerSecond * circumferenceFeet;
    }

    public void setRotDirection(Servo.Direction direction) {
        rotationServo.setDirection(direction);
    }
}
