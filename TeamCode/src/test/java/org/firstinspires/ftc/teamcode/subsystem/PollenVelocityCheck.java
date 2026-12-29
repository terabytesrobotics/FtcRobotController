package org.firstinspires.ftc.teamcode.subsystem;

import java.nio.file.Files;
import java.nio.file.Path;

// Host only. Compare commands for identical recorded inputs, not simulated motor responses.
public final class PollenVelocityCheck {
    private static void near(double actual, double expected) {
        assert Math.abs(actual - expected) < 1e-8 : actual + " != " + expected;
    }

    public static void main(String[] args) throws Exception {
        pollenTrim();
        PollenVelocity p = new PollenVelocity(null);
        // Regression: with both additions off, the old pollen output is unchanged.
        PollenVelocity.kI = PollenVelocity.VOLTAGE_COMP = 0;
        near(p.update(2835, 2835, .04), .70);
        near(p.update(2835, 2795, .08), .70 + .0015 * 40 * (1 - Math.exp(-1)));
        near(p.update(2835, 2614, .04), 1);
        assert !p.holding;
        near(p.update(2835, 2835, .04), .70);
        near(p.update(2800, 2810, .04), .70 * 2800 / 2835 - .015);
        near(p.update(2800, 2800, .25), .70 * 2800 / 2835);
        near(p.update(0, 0, .04), 0);
        near(p.update(2800, Double.NaN, .04), 0);
        near(p.update(2835, 2900, .04), .70 - .0015 * 65);
        ShooterCalibration sweep = ShooterCalibration.decode("1000,1500,2000,2835,3200,3700,4200");
        PollenVelocity calibrated = new PollenVelocity(sweep);
        near(calibrated.update(2835, 2835, .04), .60);
        assert ShooterCalibration.POLLEN.equals("pollen-1to1");
        assert ShooterCalibration.NECTAR.equals("nectar-1to1");
        NectarVelocity nectar = new NectarVelocity(null);
        near(nectar.update(2835, 2835, .04), .70);
        near(nectar.update(2835, 2795, .08), .70 + .0015 * 40 * (1 - Math.exp(-1)));
        near(nectar.update(2835, 2614, .04), 1);
        assert !nectar.holding && calibrated.holding;
        try {
            PollenVelocity.FEEDFORWARD = .35;
            PollenVelocity.kP = .001;
            near(calibrated.update(2835, 2835, .04), .30);
            near(p.update(2835, 2800, .25), .385);
            PollenVelocity.kP = Double.NaN;
            near(p.update(2835, 0, .04), 0);
            assert p.invalidSettings;
            near(nectar.update(2835, 2835, .04), .70);
            NectarVelocity.kP = .001;
            NectarVelocity.FEEDFORWARD = .50;
            near(nectar.update(2835, 2800, .25), .535);
            PollenVelocity.kP = .001;
            near(calibrated.update(2835, 2835, .04), .30);
            NectarVelocity.FEEDFORWARD = Double.NaN;
            near(nectar.update(2835, 2800, .04), 0);
            assert nectar.invalidSettings && !calibrated.invalidSettings;
        } finally {
            NectarVelocity.FEEDFORWARD = .70;
            NectarVelocity.kP = .0015;
            PollenVelocity.FEEDFORWARD = .70;
            PollenVelocity.kP = .0015;
            PollenVelocity.kI = .001;
            PollenVelocity.VOLTAGE_COMP = 1;
        }
        System.out.println("Pollen/Nectar hold, recovery, reset, calibration and independent tuning passed");
        for (String file : args) replay(file);
    }

    private static void pollenTrim() {
        double[] volts = {12};
        PollenVelocity p = new PollenVelocity(null, () -> volts[0]);
        NectarVelocity nectar = new NectarVelocity(null);
        near(p.update(2835, 2755, .04), .82);
        near(p.update(2835, 2755, .10), .828);
        for (int i=0; i<60; i++) {
            near(nectar.update(2835, 2755, .04), .82);
            p.update(2835, 2755, .04);
        }
        near(p.integralDuty, .08);
        near(p.update(2835, 2500, .04), 1);
        near(p.update(2835, 2835, .04), .78);
        PollenVelocity.I_LIMIT = .02;
        near(p.update(2835, 2835, .04), .72);
        PollenVelocity.I_LIMIT = .08;
        near(p.update(2800, 2800, .04), .70 * 2800 / 2835);
        for (int i=0; i<60; i++) p.update(2835, 2915, .04);
        near(p.integralDuty, -.08);
        near(p.update(2835, 2835, .16), .70);
        p.reset();
        PollenVelocity.FEEDFORWARD = .89;
        for (int i=0; i<50; i++) near(p.update(2835, 2755, .04), 1);
        near(p.integralDuty, 0);
        PollenVelocity.FEEDFORWARD = .01;
        p.reset();
        for (int i=0; i<50; i++) near(p.update(2835, 2915, .04), 0);
        near(p.integralDuty, 0);
        p.reset();
        PollenVelocity.FEEDFORWARD = .70;
        p.update(2835, 2755, .04);
        p.update(2835, 2755, .04);
        assert p.integralDuty > 0;
        near(p.update(0, 2500, .04), 0);
        near(p.integralDuty, 0);
        volts[0] = 10.5;
        near(p.update(2835, 2835, .04), .80);
        near(p.update(2835, 2755, .04), p.feedforward + p.correction + p.integralDuty);
        assert p.integralDuty > 0;
        PollenVelocity.kI = 0;
        p.update(2835, 2755, .04);
        near(p.integralDuty, 0);
        PollenVelocity.kI = .001;
        p.reset();
        volts[0] = 13;
        near(p.update(2835, 2835, .04), .70 * 12 / 13);
        p.reset();
        volts[0] = 9;
        near(p.update(2835, 2835, .04), .805);
        p.reset();
        volts[0] = 10.5;
        near(p.update(2835, 2835, .04), .80);
        volts[0] = 12;
        p.update(2835, 2835, .10);
        near(p.voltageScale, 12 / (12 - 1.5 * Math.exp(-.4)));
        for (double bad : new double[]{Double.NaN, 0, -1, Double.POSITIVE_INFINITY}) {
            volts[0] = bad;
            near(p.update(2835, 2835, .04), .70);
            near(p.voltageScale, 1);
        }
        volts[0] = 10.5;
        ShooterCalibration sweep = ShooterCalibration.decode("1000,1500,2000,2835,3200,3700,4200");
        PollenVelocity calibrated = new PollenVelocity(sweep, () -> volts[0]);
        PollenVelocity.VOLTAGE_COMP = .5;
        near(calibrated.update(2835, 2835, .04), .60 * (1 + .5 * (12 / 10.5 - 1)));
        PollenVelocity.REFERENCE_VOLTS = 10.5;
        near(calibrated.update(2835, 2835, .04), .60);
        PollenVelocity.REFERENCE_VOLTS = 12;
        PollenVelocity.VOLTAGE_COMP = 1.1;
        near(p.update(2835, 2835, .04), 0);
        assert p.invalidSettings;
        PollenVelocity.VOLTAGE_COMP = 1;
        PollenVelocity.I_LIMIT = -1;
        near(p.update(2835, 2835, .04), 0);
        PollenVelocity.I_LIMIT = .08;
        PollenVelocity.kI = Double.NaN;
        near(p.update(2835, 2835, .04), 0);
        near(nectar.update(2835, 2755, .04), .82);
        PollenVelocity.kI = .001;
        System.out.println("Pollen integral bounds, anti-windup, voltage, fallback and independent Nectar passed");
    }

    private static void replay(String file) throws Exception {
        PollenVelocity p = new PollenVelocity(null);
        int n = 0;
        double oldSum = 0, oldSq = 0, sum = 0, sq = 0;
        for (String line : Files.readAllLines(Path.of(file))) {
            String[] r = line.split(",");
            if (!r[4].equals("POLLEN")) continue;
            double target = Boolean.parseBoolean(r[5]) ? Double.parseDouble(r[6]) : 0;
            double rpm = Double.parseDouble(r[7]), old = Double.parseDouble(r[9]);
            double duty = p.update(target, rpm, Double.parseDouble(r[3]) / 1000);
            assert duty >= 0 && duty <= 1;
            if (target == 0) assert duty == 0;
            if (!p.holding || Double.parseDouble(r[10]) != 0) continue;
            n++;
            oldSum += old;
            oldSq += old * old;
            sum += duty;
            sq += duty * duty;
        }
        assert n > 0;
        double oldStd = Math.sqrt(oldSq/n - Math.pow(oldSum/n, 2));
        double newStd = Math.sqrt(sq/n - Math.pow(sum/n, 2));
        System.out.printf("%d in-band, kicker-off samples: duty SD %.2f -> %.2f percentage points%n",
                n, 100 * oldStd, 100 * newStd);
    }
}
