package org.firstinspires.ftc.teamcode.subsystem;

// One completed sweep per shooter. RPM is always gearbox output, before the chain.
public final class ShooterCalibration {
    public static final int STEPS = 7;
    private final double[] rpm = new double[STEPS];

    public static double duty(int step) {
        return (3 + step) / 10.0; // 30% through 90%
    }

    public boolean record(int step, double measuredRpm) {
        double previous = step == 0 ? 0 : rpm[step - 1];
        if (!Double.isFinite(measuredRpm) || measuredRpm <= previous) return false;
        rpm[step] = measuredRpm;
        return true;
    }

    public double dutyForRpm(double targetRpm) {
        // Interpolate from zero below the first sample; don't extrapolate above the last.
        if (targetRpm <= 0) return 0;
        double lowRpm = 0, lowDuty = 0;
        for (int i = 0; i < STEPS; i++) {
            if (targetRpm <= rpm[i]) {
                double fraction = (targetRpm - lowRpm) / (rpm[i] - lowRpm);
                return lowDuty + fraction * (duty(i) - lowDuty);
            }
            lowRpm = rpm[i];
            lowDuty = duty(i);
        }
        return lowDuty;
    }

    // Version the duty schedule and hardware so old percentage data cannot be read as RPM.
    public static final String STORE = "shooter-rpm-30-to-90-v1";
    public static final String POLLEN = "pollen-1to1";
    public static final String NECTAR = "nectar-3p7to1";

    public String encode() {
        StringBuilder data = new StringBuilder();
        for (int i = 0; i < STEPS; i++) {
            if (rpm[i] <= 0) throw new IllegalStateException("Incomplete RPM sweep");
            if (i > 0) data.append(',');
            data.append(rpm[i]);
        }
        return data.toString();
    }

    public static ShooterCalibration decode(String data) {
        if (data == null) return null;
        String[] values = data.split(",", -1);
        if (values.length != STEPS) return null;
        ShooterCalibration curve = new ShooterCalibration();
        try {
            for (int i = 0; i < STEPS; i++) {
                if (!curve.record(i, Double.parseDouble(values[i]))) return null;
            }
            return curve;
        } catch (NumberFormatException e) {
            return null;
        }
    }
}
