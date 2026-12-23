package org.firstinspires.ftc.teamcode.training;

import java.util.UUID;

// One encoder load event, not an assertion that a ball scored or even exited.
public final class Shot {
    public enum Wheel { POLLEN, NECTAR }
    public enum Outcome { UNKNOWN, SUCCESS, FAILURE }
    public enum Note { UNKNOWN, HIGH, LOW, LEFT, RIGHT, SHORT, LONG, OFF_AXIS, SIDE, BOUNCED_OUT, SETTLED, JAM, FALSE_TRIGGER, WRONG_CELL, TIPPING, OTHER }

    public String id;
    public long timeMs, editedMs;
    public Wheel wheel;
    public String alliance, cell, source;
    public Outcome outcome = Outcome.UNKNOWN;
    public Note note = Note.UNKNOWN;
    public Double xIn, yIn, headingDeg, rangeIn, requiredDeg, aimErrorDeg;
    public double pivotForwardIn, pivotLeftIn, commandedDeg, trimDeg;
    public Double modelFps;
    public double explorationFps;
    public boolean following;
    public double targetRpm, targetFps;
    public Double measuredRpm, impactRpm, measuredFps;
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

    private Shot() {}

    public static Shot create() {
        Shot shot = new Shot();
        shot.id = UUID.randomUUID().toString();
        return shot;
    }

    public boolean usable() {
        return upConfirmed && (outcome == Outcome.SUCCESS || outcome == Outcome.FAILURE)
                && note != Note.FALSE_TRIGGER && note != Note.JAM && note != Note.WRONG_CELL && note != Note.TIPPING
                && rangeIn != null && aimErrorDeg != null && Double.isFinite(rangeIn) && rangeIn > 0
                && Math.abs(aimErrorDeg) <= ShotCurve.MAX_AIM_ERROR_DEG && measuredFps != null
                && measuredFps > 0 && Double.isFinite(measuredFps)
                && targetFps > 0 && Math.abs(measuredFps / targetFps - 1) <= .05;
    }
}
