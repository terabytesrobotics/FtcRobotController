package org.firstinspires.ftc.teamcode.training;

import java.util.UUID;

// One encoder load event, not an assertion that a ball scored or even exited.
public final class Shot {
    public enum Wheel { POLLEN, NECTAR }
    public enum Outcome { UNKNOWN, SUCCESS, FAILURE }
    public enum Note { UNKNOWN, HIGH, LOW, LEFT, RIGHT, SHORT, LONG, OFF_AXIS, SIDE, BOUNCED_OUT, SETTLED, JAM, FALSE_TRIGGER, WRONG_CELL, TIPPING, OTHER }

    public String id;
    public String runId;
    public String opMode;
    public Long sampleMs, videoMs;
    public Integer eventNumber;
    public Double theoryWheelFps, speedTrimFps, cellCenterHeightIn;
    public long timeMs, editedMs;
    public Wheel wheel;
    public String alliance, cell, source;
    public Outcome outcome = Outcome.UNKNOWN;
    public Note note = Note.UNKNOWN;
    public Double xIn, yIn, headingDeg, rangeIn, requiredDeg, aimErrorDeg;
    public Double cellXIn, cellYIn, originalRangeIn, originalRequiredDeg, originalAimErrorDeg;
    public double pivotForwardIn, pivotLeftIn, commandedDeg, trimDeg;
    public Double modelFps;
    public double explorationFps;
    public boolean following;
    public double targetRpm, targetFps;
    public Double measuredRpm, impactRpm, measuredFps;
    // New pollen records only. measured* is the learning input, steady* when available.
    public Double preDipRpm, preDipFps, steadyRpm, steadyFps;
    public double duty, kickerDuty, loopMs;
    public Double volts, amps, theoryFps;
    public boolean upConfirmed;
    public boolean reviewed;
    public Double releaseHeightIn, elevationDeg, transfer, aimDepthIn;
    public String practiceCue;
    public Double pollenForwardIn, pollenLeftIn, nectarForwardIn, nectarLeftIn;
    public Double pollenCommandDeg, nectarCommandDeg;
    // [milliseconds relative to the event, encoder-derived surface ft/s]
    public double[][] trace;
    // [milliseconds relative to the event, shooter motor amps], absent on older shots.
    public double[][] currentTrace;

    private Shot() {}

    public static Shot create() {
        Shot shot = new Shot();
        shot.id = UUID.randomUUID().toString();
        return shot;
    }

    // A scored review is the spotter's confirmation, not a tilt measurement.
    boolean scoredAttempt() {
        return (outcome == Outcome.SUCCESS || outcome == Outcome.FAILURE)
                && note != Note.FALSE_TRIGGER && note != Note.JAM && note != Note.WRONG_CELL && note != Note.TIPPING;
    }

    public boolean usable() {
        return exclusionReason() == null;
    }

    public String exclusionReason() {
        if (!scoredAttempt()) return reviewed ? "Skipped or invalid" : "Awaiting review";
        if (rangeIn == null || !Double.isFinite(rangeIn) || rangeIn <= 0) return "No valid range";
        if (!ShotCurve.inRange(rangeIn)) return "Outside 20–80 in";
        if (aimErrorDeg == null || !Double.isFinite(aimErrorDeg)) return "No aim data";
        if (Math.abs(aimErrorDeg) > ShotCurve.MAX_AIM_ERROR_DEG) return "Aim error > 3°";
        if (measuredFps == null || !Double.isFinite(measuredFps) || measuredFps <= 0
                || !Double.isFinite(targetFps) || targetFps <= 0) return "No valid speed";
        return Math.abs(measuredFps / targetFps - 1) > .05 ? "Speed error > 5%" : null;
    }
}
