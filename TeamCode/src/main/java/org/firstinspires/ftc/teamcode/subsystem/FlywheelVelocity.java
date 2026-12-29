package org.firstinspires.ftc.teamcode.subsystem;

/** All speeds are gearbox output RPM; commands are fractions of full duty. */
public abstract class FlywheelVelocity {
    public static final double REFERENCE_RPM = 2835, STEP_RPM = 25;
    static final double DEFAULT_KP = .0015;
    static final double NOMINAL_DUTY = .70;
    private static final double HOLD_TAU_SECONDS = .080;
    private static final double HOLD_BAND = .04;

    private double previousTarget, filteredRpm = Double.NaN;
    private final ShooterCalibration calibration;
    double feedbackRpm, feedforward, correction;
    boolean holding, invalidSettings;

    FlywheelVelocity(ShooterCalibration calibration) {
        this.calibration = calibration;
    }

    boolean calibrated() { return calibration != null; }

    void reset() {
        previousTarget = 0;
        filteredRpm = Double.NaN;
        holding = false;
        feedbackRpm = feedforward = correction = 0;
    }

    abstract double update(double target, double rawRpm, double dtSeconds);

    final double regulate(double target, double rawRpm, double dtSeconds, double gain, double duty) {
        invalidSettings = !Double.isFinite(gain) || gain < 0 || !Double.isFinite(duty) || duty < 0 || duty > 1;
        if (invalidSettings || !Double.isFinite(rawRpm) || !Double.isFinite(target) || target <= 0) {
            reset();
            return 0;
        }

        // Never carry spin-up or a dip into the holding filter.
        holding = Math.abs(rawRpm - target) <= HOLD_BAND * target;
        boolean continuous = dtSeconds > 0 && dtSeconds <= .150 && target == previousTarget;
        boolean steady = holding && continuous && Double.isFinite(filteredRpm);
        if (steady) {
            double weight = 1 - Math.exp(-dtSeconds / HOLD_TAU_SECONDS);
            feedbackRpm = filteredRpm + weight * (rawRpm - filteredRpm);
        } else {
            feedbackRpm = rawRpm;
        }
        filteredRpm = holding ? feedbackRpm : Double.NaN;
        previousTarget = target;

        // At the default knob position a saved sweep retains its original shape and scale.
        double base = calibration == null ? NOMINAL_DUTY * target / REFERENCE_RPM : calibration.dutyForRpm(target);
        feedforward = base * (duty / NOMINAL_DUTY);
        correction = gain * (target - feedbackRpm);
        return output(target - feedbackRpm, dtSeconds, continuous, steady);
    }

    double output(double errorRpm, double dtSeconds, boolean continuous, boolean steady) {
        feedforward = Math.min(1, feedforward);
        return Math.max(0, Math.min(1, feedforward + correction));
    }
}
