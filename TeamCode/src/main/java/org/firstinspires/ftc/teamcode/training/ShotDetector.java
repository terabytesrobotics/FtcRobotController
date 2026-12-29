package org.firstinspires.ftc.teamcode.training;

// Infer a flywheel load, not a confirmed exit. No button or kicker input.
public final class ShotDetector {
    private static final long STABLE_MS = 100, WINDOW_MS = 100, MAX_GAP_MS = 150, REFRACTORY_MS = 250;
    private static final double STEADY_BAND = .04, POLLEN_DROP = .03, NECTAR_DROP = .06, CURRENT_RISE_A = 1.0;
    private final boolean pollen;
    // Only manual pollen: recent [ms, RPM, A] before a possible below-target load.
    private final java.util.ArrayDeque<double[]> local;
    private long localDip = -1;
    private double localRpm, localAmps, peakAmps, minRpm;
    private long lastSample = -1, stableSince = -1, lastSteady, lastShot = -1000;
    private long firstLow = -1;
    private double previousTarget, baselineAmps, steadyRpm, smoothedRpm;
    private boolean armed, currentRise, dip;

    // Last decision for the diagnostic CSV, including evidence cleared by reset().
    boolean armedBefore, dipSeen, riseSeen;
    double referenceRpm, referenceAmps;
    long referenceAgeMs;
    String decision;

    public ShotDetector(Shot.Wheel wheel) {
        this(wheel, false);
    }

    ShotDetector(Shot.Wheel wheel, boolean allowOffSpeed) {
        pollen = wheel == Shot.Wheel.POLLEN;
        local = pollen && allowOffSpeed ? new java.util.ArrayDeque<>() : null;
    }

    public double preDipRpm() { return steadyRpm; }
    public long preDipMs() { return lastSteady; }

    private void reset() {
        stableSince = -1;
        firstLow = -1;
        armed = currentRise = dip = false;
    }

    public boolean sample(long ms, boolean enabled, double target, double rpm, double amps) {
        boolean restart = target != previousTarget || ms <= lastSample || ms - lastSample > WINDOW_MS;
        boolean hit = onTarget(ms, enabled, target, rpm, amps);
        if (local == null) return hit;
        if (restart || hit || !enabled || !Double.isFinite(target) || target <= 0
                || !Double.isFinite(rpm) || !Double.isFinite(amps) || amps < 0
                || ms - lastShot < REFRACTORY_MS) {
            local.clear();
            localDip = -1;
            return hit;
        }
        return offSpeed(ms, target, rpm, amps);
    }

    private boolean offSpeed(long ms, double target, double rpm, double amps) {
        // Freeze the independent baseline on the first sharp dip. Require a second
        // low sample and a current bump; slow battery sag alone is not a shot.
        if (localDip >= 0) {
            if (ms - localDip <= WINDOW_MS && rpm < .96 * localRpm) {
                peakAmps = Math.max(peakAmps, amps);
                minRpm = Math.min(minRpm, rpm);
                if (minRpm > .95 * localRpm || peakAmps - localAmps < .15) return false;
                referenceRpm = steadyRpm = localRpm;
                referenceAmps = localAmps;
                lastSteady = (long)local.getLast()[0];
                referenceAgeMs = ms - lastSteady;
                armedBefore = dipSeen = riseSeen = true;
                local.clear();
                localDip = -1;
                boolean hit = confirm(ms);
                if (hit) decision = "HIT_OFF_SPEED";
                return hit;
            }
            local.clear();
            localDip = -1;
        }
        while (!local.isEmpty() && ms - local.getFirst()[0] > 300) local.removeFirst();
        if (local.size() >= 3 && ms - local.getFirst()[0] >= 150) {
            double sum = 0, current = 0, lo = Double.POSITIVE_INFINITY, hi = 0;
            for (double[] point : local) {
                sum += point[1];
                current += point[2];
                lo = Math.min(lo, point[1]);
                hi = Math.max(hi, point[1]);
            }
            double mean = sum / local.size();
            if (mean >= .80 * target && mean < .98 * target && hi - lo <= .05 * mean
                    && rpm < .96 * mean) {
                localDip = ms;
                localRpm = mean;
                localAmps = current / local.size();
                peakAmps = amps;
                minRpm = rpm;
                return false;
            }
        }
        local.addLast(new double[]{ms, rpm, amps});
        return false;
    }

    private boolean onTarget(long ms, boolean enabled, double target, double rpm, double amps) {
        armedBefore = armed;
        referenceRpm = armed ? (pollen ? smoothedRpm : steadyRpm) : Double.NaN;
        referenceAmps = armed ? baselineAmps : Double.NaN;
        referenceAgeMs = armed ? ms - lastSteady : -1;
        dipSeen = riseSeen = false;
        decision = null;
        boolean validCurrent = Double.isFinite(amps) && amps >= 0;
        if (!enabled || !Double.isFinite(target) || target <= 0 || !Double.isFinite(rpm)
                || rpm < 0 || (!pollen && !validCurrent)) {
            decision = enabled ? "INVALID" : "OFF";
            reset();
            return false;
        }
        if (target != previousTarget || ms < lastSample || ms - lastSample > MAX_GAP_MS) {
            decision = target != previousTarget ? "TARGET_CHANGE" : "GAP";
            reset();
        }
        previousTarget = target;
        lastSample = ms;
        boolean steady = Math.abs(rpm - target) <= STEADY_BAND * target;
        if (armed && pollen) {
            // Enter below 96%; allow a partial rebound on the confirming sample.
            double lowThreshold = firstLow < 0 ? STEADY_BAND : POLLEN_DROP;
            if (rpm < target * (1 - lowThreshold)) {
                if (firstLow < 0) firstLow = ms;
                dip |= referenceRpm - rpm >= POLLEN_DROP * target;
                currentRise |= validCurrent && amps - baselineAmps >= CURRENT_RISE_A;
                dipSeen = dip;
                riseSeen = currentRise;
                if (ms - firstLow > WINDOW_MS) {
                    decision = "WINDOW_EXPIRED";
                    reset();
                } else if (dip && ms > firstLow) {
                    return confirm(ms);
                } else decision = "WAIT_RPM";
                return false;
            }
            firstLow = -1;
            dip = currentRise = false;
        } else if (armed) {
            // Nectar: freeze the baseline through a brief load; either sensor can respond first.
            if (ms - lastSteady > WINDOW_MS) {
                decision = "WINDOW_EXPIRED";
                dipSeen = dip;
                riseSeen = currentRise;
                reset();
            } else {
                currentRise |= amps - baselineAmps >= CURRENT_RISE_A;
                dip |= !steady && steadyRpm - rpm >= NECTAR_DROP * target;
                dipSeen = dip;
                riseSeen = currentRise;
                if (dip && currentRise && ms - lastShot >= REFRACTORY_MS) return confirm(ms);
                if (!steady || currentRise || dip) {
                    decision = dip && currentRise ? "REFRACTORY" : dip ? "WAIT_CURRENT" : "WAIT_RPM";
                    return false;
                }
            }
        }
        if (!steady) {
            if (decision == null) decision = "OFF_SPEED";
            reset();
            return false;
        }
        if (stableSince < 0) {
            stableSince = ms;
            smoothedRpm = rpm;
            baselineAmps = validCurrent ? amps : Double.NaN;
        } else {
            smoothedRpm += .25 * (rpm - smoothedRpm);
            if (validCurrent) baselineAmps = Double.isFinite(baselineAmps)
                    ? baselineAmps + .25 * (amps - baselineAmps) : amps;
        }
        steadyRpm = rpm;
        lastSteady = ms;
        armed = ms - stableSince >= STABLE_MS;
        if (decision == null) decision = armed ? "ARMED" : "STABILIZING";
        return false;
    }

    private boolean confirm(long ms) {
        boolean hit = ms - lastShot >= REFRACTORY_MS;
        decision = hit ? "HIT" : "REFRACTORY";
        if (hit) lastShot = ms;
        reset();
        return hit;
    }
}
