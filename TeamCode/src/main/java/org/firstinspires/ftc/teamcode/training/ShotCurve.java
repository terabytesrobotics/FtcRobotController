package org.firstinspires.ftc.teamcode.training;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

// A local estimate, not a ballistic law. Never bridge an untested range or speed bucket.
public final class ShotCurve {
    public static final double MAX_AIM_ERROR_DEG = 3;
    static final int RANGE_IN = 6, SPEED_FPS = 2;
    static int rangeGroup(double inches) { return (int)Math.round(inches/RANGE_IN)*RANGE_IN; }
    static int speedGroup(double fps) { return (int)Math.round(fps/SPEED_FPS)*SPEED_FPS; }
    public final List<Row> rows = new ArrayList<>();

    public static final class Trials {
        public int speed, attempts;
        public final List<Double> makes = new ArrayList<>();
        public double low, high;
        public boolean supported;

        void summarize() {
            Collections.sort(makes);
            double p = (double) makes.size() / attempts;
            double z = 1.96, zz = z * z;
            double center = (p + zz / (2 * attempts)) / (1 + zz / attempts);
            double radius = z * Math.sqrt((p * (1 - p) + zz / (4 * attempts)) / attempts)
                    / (1 + zz / attempts);
            low = Math.max(0, center - radius);
            high = Math.min(1, center + radius);
            supported = attempts >= 5 && p >= .75 && low > .50;
        }

        // Use a measured success, never a speed inferred between disjoint clusters.
        double median() { return makes.get((makes.size() - 1) / 2); }
    }

    public static final class Row {
        public int range, total, successes, failures, eligible;
        public final List<Trials> trials = new ArrayList<>();
        public Double target;
        public final List<double[]> bands = new ArrayList<>();

        void summarize() {
            for (Trials trial : trials) trial.summarize();
            int start = 0, longest = 1;
            for (int i = 0; i < trials.size(); i++) {
                Trials t = trials.get(i);
                if (!t.supported) continue;
                if (i == 0 || !trials.get(i - 1).supported
                        || trials.get(i - 1).speed + SPEED_FPS != t.speed) start = i;
                boolean end = i + 1 == trials.size() || trials.get(i + 1).speed != t.speed + SPEED_FPS;
                if (!end) end = !trials.get(i + 1).supported;
                if (!end || start == i) continue;
                double lo = trials.get(start).median(), hi = t.median();
                bands.add(new double[]{lo, hi, hi - lo});
                if (i - start + 1 > longest) {
                    longest = i - start + 1;
                    target = trials.get((start + i) / 2).median();
                }
            }
        }
    }

    public static ShotCurve fit(List<Shot> shots, Shot.Wheel wheel) {
        Map<Integer, Row> byRange = new TreeMap<>();
        for (Shot shot : shots) {
            if (shot.wheel != wheel || shot.rangeIn == null || !Double.isFinite(shot.rangeIn)) continue;
            int range = rangeGroup(shot.rangeIn);
            Row row = byRange.computeIfAbsent(range, r -> new Row());
            row.range = range;
            row.total++;
            if (shot.outcome == Shot.Outcome.SUCCESS) row.successes++;
            if (shot.outcome == Shot.Outcome.FAILURE) row.failures++;
            if (!shot.usable()) continue;
            row.eligible++;
            int speed = speedGroup(shot.measuredFps);
            int index = 0;
            while (index < row.trials.size() && row.trials.get(index).speed < speed) index++;
            if (index == row.trials.size() || row.trials.get(index).speed != speed)
                row.trials.add(index, new Trials());
            Trials trial = row.trials.get(index);
            trial.speed = speed;
            trial.attempts++;
            if (shot.outcome == Shot.Outcome.SUCCESS) trial.makes.add(shot.measuredFps);
        }
        ShotCurve curve = new ShotCurve();
        for (Row row : byRange.values()) {
            row.summarize();
            curve.rows.add(row);
        }
        return curve;
    }

    public Row at(double rangeIn) {
        if (!Double.isFinite(rangeIn) || rangeIn <= 0) return null;
        long bin = Math.round(rangeIn / RANGE_IN) * RANGE_IN;
        for (Row row : rows) if (row.range == bin) return row;
        return null;
    }

    public double predict(double rangeIn) {
        Row row = at(rangeIn);
        return row == null || row.target == null ? Double.NaN : row.target;
    }

    public double recommendedRPM(double rangeIn, double aimErrorDeg, double offsetFps,
                                 double fpsPerRpm, double maxRpm) {
        if (!Double.isFinite(aimErrorDeg) || Math.abs(aimErrorDeg) > MAX_AIM_ERROR_DEG) return Double.NaN;
        double rpm = (predict(rangeIn) + offsetFps) / fpsPerRpm;
        return rpm > 0 && rpm <= maxRpm ? rpm : Double.NaN;
    }
}
