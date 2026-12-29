package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class NectarVelocity extends FlywheelVelocity {
    public static volatile double kP = DEFAULT_KP;
    public static volatile double FEEDFORWARD = NOMINAL_DUTY;

    public NectarVelocity(ShooterCalibration calibration) {
        super(calibration);
    }

    @Override double update(double target, double rawRpm, double dtSeconds) {
        return regulate(target, rawRpm, dtSeconds, kP, FEEDFORWARD);
    }
}
