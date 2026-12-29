package org.firstinspires.ftc.teamcode.training;

import java.util.ArrayList;
import java.util.List;

import static java.lang.Math.*;

// The model takes exact distances and measured surface speeds. Only the plots and
// the numeric search for supported intervals are sampled; no training buckets.
public final class ShotCurve {
    public static final double MAX_AIM_ERROR_DEG = 3;
    public static final int MIN_RANGE_IN = 20, MAX_RANGE_IN = 80;
    static final double DISTANCE_RADIUS = 5, SPEED_RADIUS = 1.8;
    private static final double STEP = .125, MIN_WIDTH = .5;

    public static boolean inRange(double inches) {
        return inches >= MIN_RANGE_IN && inches <= MAX_RANGE_IN;
    }

    private final List<Shot> observations = new ArrayList<>();
    private Row last;

    public static ShotCurve fit(List<Shot> shots, Shot.Wheel wheel) {
        ShotCurve curve = new ShotCurve();
        for (Shot s : shots)
            if (s.wheel == wheel && s.usable()) curve.observations.add(s);
        return curve;
    }

    private static double kernel(double delta, double radius) {
        double x = delta / radius;
        if (abs(x) >= 1) return 0;
        double w = 1 - x*x;
        return w*w;
    }

    public static final class Estimate {
        public double speed, probability, low, high, weight;
        public int attempts, makes;
        public boolean supported;
        private transient double madeWeight;

        private void finish() {
            // Half a make and half a miss keep small samples away from 0/100%.
            probability = (madeWeight + .5) / (weight + 1);
            // Approximate Wilson limits on weighted observations, not independent
            // replications. Fractional mass discounts even equally distant shots.
            double z = 1.96, zz = z*z;
            double center = (madeWeight + zz/2) / (weight + zz);
            double radius = z * sqrt(madeWeight * (1 - madeWeight/weight) + zz/4) / (weight + zz);
            low = max(0, center-radius);
            high = min(1, center+radius);
            supported = attempts >= 5 && weight >= 4 && probability >= .75 && low > .50;
        }
    }

    // A null estimate means no evidence, never a predicted miss.
    public Estimate estimate(double inches, double fps) {
        if (!inRange(inches) || !Double.isFinite(fps) || fps <= 0) return null;
        Estimate e = new Estimate();
        e.speed = fps;
        for (Shot s : observations) {
            double w = kernel(s.rangeIn-inches, DISTANCE_RADIUS) * kernel(s.measuredFps-fps, SPEED_RADIUS);
            if (w <= 0) continue;
            e.weight += w;
            e.attempts++;
            if (s.outcome == Shot.Outcome.SUCCESS) {
                e.madeWeight += w;
                e.makes++;
            }
        }
        if (e.weight < .5) return null;
        e.finish();
        return e;
    }

    public static final class Row {
        public double range;
        public int eligible, successes, failures;
        public Double target, trainingSeed;
        public Estimate best;
        public final List<double[]> bands = new ArrayList<>();
        // Only sent for the interactive chart, never calculated by a second JS fit.
        public final List<Estimate> profile = new ArrayList<>();

        public boolean contains(double fps) {
            for (double[] band : bands) if (fps>=band[0] && fps<=band[1]) return true;
            return false;
        }
    }

    public Row at(double inches) {
        if (!inRange(inches)) return null;
        if (last == null || last.range != inches) last = evaluate(inches, false);
        return last;
    }

    private Row evaluate(double inches, boolean chart) {
        Row r = new Row();
        r.range = inches;
        double first = Double.POSITIVE_INFINITY, end = 0;
        for (Shot s : observations) {
            if (abs(s.rangeIn-inches) >= DISTANCE_RADIUS) continue;
            r.eligible++;
            if (s.outcome == Shot.Outcome.SUCCESS) r.successes++;
            else r.failures++;
            first = min(first,s.measuredFps);
            end = max(end,s.measuredFps);
        }
        if (r.eligible == 0) return r;
        // Search only between observed speeds. Visit both endpoints exactly.
        if (end-first>1024*STEP) return r; // malformed span: never coarsen the search across a gap
        int steps = (int) ceil((end-first)/STEP);
        Estimate strongest = null, seed = null;
        double start = Double.NaN, lastAnchor = 0;
        for (int i=0; i<=steps; i++) {
            double speed = i==steps ? end : first+(end-first)*i/steps;
            Estimate e = estimate(inches,speed);
            if (e != null) {
                if (chart) r.profile.add(e);
                if (strongest==null || e.weight>strongest.weight) strongest=e;
                if (e.madeWeight>=1.25 && (seed==null || e.low>seed.low)
                        && repeated(inches,speed,1.0)) seed=e;
            }
            if (e == null || !e.supported || r.eligible<10) {
                if (Double.isFinite(start)) addBand(r,start,lastAnchor);
                start=Double.NaN;
                continue;
            }
            // Trim each continuous supported span to replicated measured makes.
            // A dense cluster alone cannot supply both ends of a speed band.
            if (repeated(inches,speed,.25)) {
                if (!Double.isFinite(start)) start=speed;
                lastAnchor=speed;
            }
        }
        if (Double.isFinite(start)) addBand(r,start,lastAnchor);
        if (r.target != null) r.best=estimate(inches,r.target);
        else if (seed!=null) {
            // Refine the local maximum, so Follow isn't quantized to the plot grid.
            for (double delta=STEP/2; delta>.001; delta/=2) {
                double center=seed.speed;
                for (int direction=-1; direction<=1; direction+=2) {
                    double speed=center+direction*delta;
                    if (speed<first || speed>end) continue;
                    Estimate candidate=estimate(inches,speed);
                    if (candidate!=null && candidate.low>seed.low && candidate.madeWeight>=1.25
                            && repeated(inches,speed,1.0)) seed=candidate;
                }
            }
            r.trainingSeed=seed.speed;
            r.best=seed;
        } else r.best=strongest;
        return r;
    }

    private boolean repeated(double inches, double speed, double tolerance) {
        int count=0;
        for (Shot s:observations) {
            if (s.outcome==Shot.Outcome.SUCCESS && abs(s.rangeIn-inches)<=3
                    && abs(s.measuredFps-speed)<=tolerance && ++count>=2) return true;
        }
        return false;
    }

    private void addBand(Row r,double lo,double hi) {
        if (hi-lo<=MIN_WIDTH) return;
        double center=(lo+hi)/2;
        Estimate e=estimate(r.range,center);
        if (e==null || !e.supported) return;
        r.bands.add(new double[]{lo,hi,hi-lo});
        for (double[] band:r.bands) if (band[2]>hi-lo) return;
        r.target=center;
    }

    // Plot samples overlap. They are not independent experiments or training bins.
    public List<Row> chartRows() {
        List<Row> rows=new ArrayList<>();
        for (int i=MIN_RANGE_IN; i<=MAX_RANGE_IN; i++) {
            Row r=evaluate(i,true);
            if (r.best!=null) rows.add(r);
        }
        return rows;
    }

    public double predict(double rangeIn) {
        Row row = at(rangeIn);
        return row == null || row.target == null ? Double.NaN : row.target;
    }

    public double trainingBaseline(double rangeIn) {
        Row row = at(rangeIn);
        if (row == null) return Double.NaN;
        if (row.target != null) return row.target;
        return row.trainingSeed == null ? Double.NaN : row.trainingSeed;
    }

    public double recommendedRPM(double rangeIn, double aimErrorDeg, double offsetFps,
                                 double fpsPerRpm, double maxRpm) {
        return rpmForBaseline(predict(rangeIn), aimErrorDeg, offsetFps, fpsPerRpm, maxRpm);
    }

    public static double rpmForBaseline(double baselineFps, double aimErrorDeg, double offsetFps,
                                        double fpsPerRpm, double maxRpm) {
        if (!Double.isFinite(aimErrorDeg) || Math.abs(aimErrorDeg) > MAX_AIM_ERROR_DEG) return Double.NaN;
        double rpm = (baselineFps + offsetFps) / fpsPerRpm;
        return rpm > 0 && rpm <= maxRpm ? rpm : Double.NaN;
    }
}
