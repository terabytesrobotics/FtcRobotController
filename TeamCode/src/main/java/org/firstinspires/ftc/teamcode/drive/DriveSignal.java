package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.Robot.Alliance;

public final class DriveSignal {
    public static final DriveSignal ZERO = new DriveSignal(0.0, 0.0, 0.0);
    private static final double STICK_DEADBAND = .05;
    private static final double TRANSLATION_SCALE = .75, TURN_SCALE = .50;

    // Direct robot-relative input.
    public static DriveSignal fromDriver(double leftX, double leftY, double rightX) {
        return scaled(axis(-leftY), axis(-leftX), axis(rightX));
    }

    public static boolean sticksNeutral(double leftX, double leftY, double rightX) {
        return axis(leftX) == 0 && axis(leftY) == 0 && axis(rightX) == 0;
    }

    // Gamepad C -> alliance view in F -> robot R. Only translation depends on heading.
    public static DriveSignal fromFieldDriver(double leftX, double leftY, double rightX,
                                               Alliance alliance, double headingRad) {
        double turn = axis(rightX);
        if (alliance == null || !Double.isFinite(headingRad)) return scaled(0, 0, turn);
        double side = alliance == Alliance.RED ? 1 : -1;
        double fieldX = side * axis(leftX);   // Red's right is toward the audience.
        double fieldY = side * axis(-leftY);  // Red looks across the field toward Blue.
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double forward = fieldX * cos + fieldY * sin;
        double left = -fieldX * sin + fieldY * cos;
        return scaled(forward, left, turn);
    }

    // Limit diagonal wheel demand in R, after rotation.
    private static DriveSignal scaled(double forward, double left, double turn) {
        if (forward == 0 && left == 0 && turn == 0) return ZERO;
        double scale = TRANSLATION_SCALE / Math.max(1, Math.abs(forward) + Math.abs(left));
        return new DriveSignal(forward * scale, left * scale, turn * TURN_SCALE);
    }

    private static double axis(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }

    private final double forward;
    private final double left;
    private final double counterclockwise;

    public DriveSignal(double forward, double left, double counterclockwise) {
        this.forward = forward;
        this.left = left;
        this.counterclockwise = counterclockwise;
    }

    public double getForward() {
        return forward;
    }

    public double getLeft() {
        return left;
    }

    public double getCounterclockwise() {
        return counterclockwise;
    }
}
