package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Constants;

public class Turret {
    private final double maxTurretRot = 350;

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
    }

    // servo to turret is 1:1.16
    public boolean rotateTo(double deg, Telemetry t) {
        deg = Math.max(-80, Math.min(deg, 80));

        double servoDeg = deg / 1.16;
        double pwm = (servoDeg + maxTurretRot / 2) / maxTurretRot;

        pwm = Math.max(0.05, Math.min(pwm, 0.95));

        rotationServo.setPosition(pwm);

        if (t != null) {
            t.addData("target turret angle", deg);
            t.addData("servo angle", servoDeg);
            t.addData("pwm", pwm);
        }

        return true;
    }

    public double getMMPerSecond(double x, double y) {
        double distance = Math.hypot(xT - x, yT - y);
        double gravityMMPS2 = Constants.GRAVITY * 1000.0;
        double thetaRad = Math.toRadians(THETA);
        double heightDifference = zT - z0;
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
