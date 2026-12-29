package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import java.util.function.DoubleSupplier;

@Config
public final class PollenVelocity extends FlywheelVelocity {
    public static volatile double kP = DEFAULT_KP;
    public static volatile double FEEDFORWARD = NOMINAL_DUTY;
    public static volatile double kI = .001; // duty / (RPM * second)
    public static volatile double I_LIMIT = .08; // absolute duty
    public static volatile double REFERENCE_VOLTS = 12;
    public static volatile double VOLTAGE_COMP = 1; // 0 = off, 1 = full correction

    private final DoubleSupplier volts;
    private double filteredVolts = Double.NaN;
    double integralDuty, voltageScale = 1;

    public PollenVelocity(ShooterCalibration calibration) {
        this(calibration, () -> Double.NaN);
    }

    public PollenVelocity(ShooterCalibration calibration, DoubleSupplier volts) {
        super(calibration);
        this.volts = volts;
    }

    @Override void reset() {
        super.reset();
        integralDuty = 0;
        filteredVolts = Double.NaN;
        voltageScale = 1;
    }

    @Override double update(double target, double rawRpm, double dtSeconds) {
        return regulate(target, rawRpm, dtSeconds, kP, FEEDFORWARD);
    }

    @Override double output(double errorRpm, double dtSeconds, boolean continuous, boolean steady) {
        double ki = kI, limit = I_LIMIT, reference = REFERENCE_VOLTS, strength = VOLTAGE_COMP;
        invalidSettings = !Double.isFinite(ki) || ki < 0 || !(limit >= 0 && limit <= 1)
                || !Double.isFinite(reference) || reference <= 0 || !(strength >= 0 && strength <= 1);
        if (invalidSettings) {
            reset();
            return 0;
        }
        if (!continuous || ki == 0) integralDuty = 0;

        double sample = strength == 0 ? Double.NaN : volts.getAsDouble();
        voltageScale = 1;
        if (Double.isFinite(sample) && sample > 0) {
            // Ignore brief load transients and limit compensation to +/-15% of the base.
            filteredVolts = !continuous || !Double.isFinite(filteredVolts) ? sample
                    : filteredVolts + (1 - Math.exp(-dtSeconds / .25)) * (sample - filteredVolts);
            voltageScale += strength * Math.max(-.15, Math.min(.15, reference / filteredVolts - 1));
        } else filteredVolts = Double.NaN;
        feedforward = Math.min(1, feedforward * voltageScale);

        // Freeze trim through a shot. Only integrate between consecutive hold samples.
        // Spend available headroom, never accumulate further into saturation.
        integralDuty = Math.max(-limit, Math.min(limit, integralDuty));
        double base = feedforward + correction;
        if (steady && ki > 0) {
            double change = ki * errorRpm * dtSeconds;
            double requested = base + integralDuty;
            if (change > 0) change = Math.min(change, Math.max(0, 1 - requested));
            else change = Math.max(change, Math.min(0, -requested));
            integralDuty = Math.max(-limit, Math.min(limit, integralDuty + change));
        }
        return Math.max(0, Math.min(1, base + integralDuty));
    }
}
