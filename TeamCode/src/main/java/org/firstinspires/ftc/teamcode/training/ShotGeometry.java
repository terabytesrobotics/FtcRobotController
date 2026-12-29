package org.firstinspires.ftc.teamcode.training;

import static java.lang.Math.*;

// Field XY and robot-forward offsets in inches. Shared by the Hub and desktop practice.
public final class ShotGeometry {
    private ShotGeometry() {}
    public static final double CELL_X = 20, CELL_Y = 12;
    public static final double POLLEN_FORWARD = 4, NECTAR_FORWARD = -4;

    // Recognize only the old team's recorded configuration, not arbitrary custom mounts.
    // Keep actual commands and the original journal intact; labels never imply a perfect aim.
    static void reinterpret(Shot s) {
        if (s.cellXIn != null || s.cellYIn != null || s.originalRangeIn != null
                || s.xIn == null || s.yIn == null || s.headingDeg == null || s.rangeIn == null
                || s.requiredDeg == null || s.aimErrorDeg == null || s.pivotLeftIn != 0
                || !Double.valueOf(-4).equals(s.pollenForwardIn) || !Double.valueOf(4).equals(s.nectarForwardIn)
                || !("Audience".equals(s.cell) || "Non-audience".equals(s.cell))
                || !("RED".equals(s.alliance) || "BLUE".equals(s.alliance))) return;
        boolean pollen = s.wheel == Shot.Wheel.POLLEN;
        if (s.pivotForwardIn != (pollen ? -4 : 4)) return;
        double x = "Audience".equals(s.cell) ? CELL_X : -CELL_X;
        int side = "RED".equals(s.alliance) ? -1 : 1;
        double h = toRadians(s.headingDeg);
        double oldX = x - s.xIn - s.pivotForwardIn * cos(h);
        double oldY = side * 13.25 - s.yIn - s.pivotForwardIn * sin(h);
        if (!(abs(hypot(oldX, oldY) - s.rangeIn) < .01)
                || !(abs(wrap(toDegrees(atan2(oldY, oldX)) - s.headingDeg - s.requiredDeg)) < .01)) return;

        s.originalRangeIn = s.rangeIn;
        s.originalRequiredDeg = s.requiredDeg;
        s.originalAimErrorDeg = s.aimErrorDeg;
        s.cellXIn = x;
        s.cellYIn = side * CELL_Y;
        s.pollenForwardIn = POLLEN_FORWARD;
        s.nectarForwardIn = NECTAR_FORWARD;
        s.pivotForwardIn = pollen ? POLLEN_FORWARD : NECTAR_FORWARD;
        double dx = x - s.xIn - s.pivotForwardIn * cos(h);
        double dy = s.cellYIn - s.yIn - s.pivotForwardIn * sin(h);
        s.rangeIn = hypot(dx, dy);
        s.requiredDeg = s.rangeIn > 1e-6 ? wrap(toDegrees(atan2(dy, dx)) - s.headingDeg) : null;
        s.aimErrorDeg = s.requiredDeg == null ? null : wrap(s.commandedDeg - s.requiredDeg);
    }

    private static double wrap(double degrees) {
        return toDegrees(atan2(sin(toRadians(degrees)), cos(toRadians(degrees))));
    }
}
