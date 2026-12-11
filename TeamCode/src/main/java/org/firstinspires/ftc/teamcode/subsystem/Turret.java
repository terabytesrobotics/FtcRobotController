package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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

    private final double MOTOR_MAX_RPM = 1620;
    private final double MOTOR_TICKS_PER_REV = 103.8;
    private final double GEAR_RATIO = 20.0 / 8.0;
    private final double TRANSFER_COEFFICIENT = 1;

    public Turret(HardwareMap hardwareMap, String rotationName, String shooterName) {
        rotationServo = hardwareMap.get(Servo.class, rotationName);
        shooterMotor = hardwareMap.get(DcMotorEx.class, shooterName);

        MotorConfigurationType motorType = shooterMotor.getMotorType().clone();

        motorType.setTicksPerRev(MOTOR_TICKS_PER_REV);
        motorType.setMaxRPM(MOTOR_MAX_RPM);

        shooterMotor.setMotorType(motorType);
    }

    // servo to turret is 1:1.16
    public boolean rotateTo(double deg, Telemetry t) {
        deg = Math.max(-203, Math.min(deg, 203));

        double servoDeg = deg / 1.16;
        double pwm = (servoDeg + maxTurretRot / 2) / maxTurretRot;

        pwm = Math.max(0.05, Math.min(pwm, 0.95));

        rotationServo.setPosition(pwm);

        t.addData("target turret angle", deg);
        t.addData("servo angle", servoDeg);
        t.addData("pwm", pwm);

        return true;
    }

    public double getMMPerSecond(double x, double y) {
//        double distance = Math.sqrt(Math.pow(xT - x, 2) + Math.pow(yT - y, 2));
        double distance = Math.hypot(xT - x, yT - y);

        double v = Math.sqrt((Constants.GRAVITY * Math.pow(distance, 2)) / (2 * Math.pow(Math.cos(Math.toRadians(THETA)), 2) * (Math.tan(Math.toRadians(THETA)) * distance - (zT - z0))));

        return v * 1000.0;
    }

    public double getMotorRPMForSpeed(double vBall) {
        double vWheel = vBall / TRANSFER_COEFFICIENT;
        double wheelRPM = (vWheel * 60.0) / (2.0 * Math.PI * SHOOTING_WHEEL_RADIUS);

        return wheelRPM / GEAR_RATIO;
    }

    public double getPowerForSpeed(double vBall) {
        double targetMotorRPM = getMotorRPMForSpeed(vBall);

        return Math.max(0, Math.min(targetMotorRPM / MOTOR_MAX_RPM, 1));
    }

    public boolean setShooterPower(double power) {
        shooterMotor.setPower(Math.max(-1, Math.min(power, 1)));

        return true;
    }

    public void setShooterDirection(DcMotorSimple.Direction direction) {
        shooterMotor.setDirection(direction);
    }

    public void setShooterRPM(double rpm) {
        shooterMotor.setVelocity(rpm * MOTOR_TICKS_PER_REV / 60.0);
    }

    public double getShooterRPM() {
        return shooterMotor.getVelocity(AngleUnit.DEGREES) * (60.0 / 360.0);
    }

    public double getShooterPower() {
        return getShooterRPM() / MOTOR_MAX_RPM;
    }

    public double getFlywheelRPM() {
        return getShooterRPM() * GEAR_RATIO;
    }

    public void setRotDirection(Servo.Direction direction) {
        rotationServo.setDirection(direction);
    }
}
