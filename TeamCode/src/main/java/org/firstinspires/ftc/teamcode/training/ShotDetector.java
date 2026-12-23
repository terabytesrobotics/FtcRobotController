package org.firstinspires.ftc.teamcode.training;

// A feeder edge alone isn't a shot. Look for a sudden load after spin-up, then require recovery.
public final class ShotDetector {
    static final long FEED_TAIL_MS = 300;
    private static final long REFRACTORY_MS = 250, MAX_GAP_MS = 150;
    private static final double DROP = .06, RECOVERED = .96;
    private long lastFeed = -1000, lastShot = -1000, lastSample = -1000;
    private double previous, previousTarget;
    private boolean armed;

    public boolean sample(long ms, boolean enabled, boolean feeding, double target, double rpm) {
        boolean valid = enabled && Double.isFinite(target) && target > 0 && Double.isFinite(rpm) && rpm >= 0;
        if (!valid || target != previousTarget || ms - lastSample > MAX_GAP_MS) {
            armed = false;
            lastFeed = -1000;
        }
        lastSample = ms;
        previousTarget = target;
        if (!valid) return false;
        if (feeding) lastFeed = ms;
        boolean hit = armed && ms - lastFeed <= FEED_TAIL_MS && ms - lastShot >= REFRACTORY_MS
                && previous - rpm >= DROP * target;
        if (hit) {
            lastShot = ms;
            armed = false;
        } else {
            armed = rpm >= RECOVERED * target;
        }
        previous = rpm;
        return hit;
    }
}
