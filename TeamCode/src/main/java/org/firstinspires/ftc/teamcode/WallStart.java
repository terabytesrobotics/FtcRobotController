package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// Provisional set-down dimensions, inches. R: +X forward, +Y left; F: +X audience, +Y blue.
public final class WallStart {
    public static final double FIELD_LENGTH = 144, FIELD_WIDTH = 144;
    public static final double LENGTH = 18, WIDTH = 16, REAR = 10, LEFT = 8;
    public static final double FRONT = LENGTH - REAR, RIGHT = WIDTH - LEFT;
    public static final double LEFT_GAP = 28;
    public final double xIn, yIn, headingDeg, stageXIn;
    private boolean attempted, written;

    // Rear flush against the end wall. Robot LEFT faces its own alliance wall in both presets.
    public WallStart(Robot.Alliance alliance) {
        boolean red = alliance == Robot.Alliance.RED;
        double end = red ? 1 : -1;
        xIn = end * (FIELD_LENGTH / 2 - REAR);
        yIn = -end * (FIELD_WIDTH / 2 - LEFT_GAP - LEFT);
        headingDeg = red ? 180 : 0;
        stageXIn = end * 46;
    }

    public Pose2D pose() {
        return new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg);
    }

    // One attempt per INIT, never on START, button repeats or sensor recovery.
    public boolean seedOnce(boolean ready, java.util.function.Predicate<Pose2D> writePose) {
        if (attempted || !ready) return false;
        attempted = true;
        written = writePose.test(pose());
        return true;
    }

    public boolean seeded() { return written; }
    public boolean writeFailed() { return attempted && !written; }

    public boolean matches(double x, double y, double heading) {
        return Math.abs(x - xIn) <= 1 && Math.abs(y - yIn) <= 1
                && Math.abs(Math.IEEEremainder(heading - headingDeg, 360)) <= 2;
    }

    // A single straight departure only. Never steer, rotate, or back toward the wall here.
    public boolean inCorridor(double x, double y, double heading) {
        double along = Math.copySign(1, xIn) * x;
        return along >= Math.abs(stageXIn) - 1 && along <= Math.abs(xIn) + 1
                && Math.abs(y - yIn) <= 1 && Math.abs(Math.IEEEremainder(heading - headingDeg, 360)) <= 2;
    }
}
