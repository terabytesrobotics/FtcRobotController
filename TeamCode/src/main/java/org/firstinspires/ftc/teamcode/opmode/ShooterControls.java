package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.ShotTheory;

/** Shared driver controls for Theoretical Shooter and both match TeleOps. */
public final class ShooterControls {
    private static final long HOLD_NS = 1_000_000_000L;
    private final boolean directFeed;
    private boolean requested, spinning, collecting, feeding;
    private boolean bumperReady, collectorReady, feedReady;
    private long pressedAt;
    private boolean holding;
    private boolean trimPollen = true;

    public ShooterControls() { this(false); }

    private ShooterControls(boolean directFeed) { this.directFeed = directFeed; }

    public static ShooterControls forMatch() { return new ShooterControls(true); }

    public void start(Gamepad pad) {
        start();
        // Discard buffered presses from INIT, including alliance selection and pose recovery.
        pad.xWasPressed();
        pad.aWasPressed();
        pad.dpadUpWasPressed();
        pad.dpadDownWasPressed();
    }

    void start() {
        trimPollen = true;
        requested = true;
        spinning = false;
        collecting = feeding = bumperReady = collectorReady = feedReady = false;
        holding = false;
    }

    public void aim(Robot robot, Gamepad pad) {
        int step = (pad.dpadUpWasPressed() ? 1 : 0) - (pad.dpadDownWasPressed() ? 1 : 0);
        adjust(robot.pollenTheory, robot.nectarTheory, pad.xWasPressed(), pad.left_bumper,
                step, pad.aWasPressed());
        robot.aimWithTheory(true);
    }

    void adjust(ShotTheory pollen, ShotTheory nectar, boolean select, boolean recovery,
                int step, boolean reset) {
        if (recovery) return; // LB + X belongs to stationary pose recovery.
        if (select) trimPollen = !trimPollen;
        (trimPollen ? pollen : nectar).adjust(step, reset);
    }

    public void report(Robot robot) {
        robot.telemetry.addData("Trim", (trimPollen ? "POLLEN" : "NECTAR") + " | X select | D-pad +/- | A zero");
        reportWheel(robot, "Pollen / ", robot.pollenTheory);
        reportWheel(robot, "Nectar / ", robot.nectarTheory);
    }

    private void reportWheel(Robot robot, String label, ShotTheory model) {
        robot.telemetry.addData(label + "Speed mode", model.mode().name());
        robot.telemetry.addData(label + "Theory", model.mode() == ShotTheory.Mode.IDLE ? "Center strip - idle speed"
                : model.blockedReason() != null ? model.blockedReason()
                : !model.inTravel() ? "Turn chassis toward CELL" : "Verify CELL up and wheel speed");
        robot.telemetry.addData(label + "Ideal ball exit (ft/s)", value(model.ballFps()));
        robot.telemetry.addData(label + "Wheel baseline (ft/s)", value(model.baselineFps()));
        robot.telemetry.addData(label + "Trim (ft/s)", model.offsetFps());
    }

    private static Object value(double speed) { return Double.isFinite(speed) ? speed : "Unavailable"; }

    // Only the calibration mode requires two theory targets to feed.
    static boolean canFeed(ShotTheory pollen, ShotTheory nectar) {
        return pollen.mode() == ShotTheory.Mode.THEORY && nectar.mode() == ShotTheory.Mode.THEORY;
    }

    public void update(Robot robot, Gamepad pad) {
        boolean valid = robot.pollenTurret.targetRPM() > 0 && robot.nectarTurret.targetRPM() > 0;
        boolean canFeed = directFeed || canFeed(robot.pollenTheory, robot.nectarTheory);
        sample(pad.right_bumper, pad.left_trigger, pad.right_trigger,
                System.nanoTime(), valid, canFeed);
        robot.setShootersEnabled(spinning);
        robot.collect(collecting ? Robot.COLLECTOR_DUTY : 0);
        if (directFeed) robot.driverKickers(feeding, collecting);
        else robot.feedShooters(feeding, collecting);
        String state = !requested ? "DRIVER OFF" : !spinning ? "PAUSED - auto resume" : "ON";
        robot.telemetry.addData("Flywheels", state + " | Hold RB 1s to toggle");
        String feedState = feeding ? "Feeding" : "Ready";
        if (!directFeed && !feedReady)
            feedState = !valid ? "No valid speed" : !canFeed ? "Check speed mode"
                    : !requested ? "Driver off" : "Release RT";
        robot.recordGates(state, feedState, null);
        robot.telemetry.addData("Collector", (collecting ? "ON 65%" : "OFF") + " | LT toggle");
        robot.telemetry.addData("Kickers", feeding ? "Both on (RT)" : collecting ? "Nectar transport (LT)" : "Off");
        robot.telemetry.addData("RT feed", directFeed ? (feeding ? "Running both" : "Hold for both")
                : !spinning || !canFeed ? "Blocked"
                : feedReady ? "Hold for both" : "Release RT first");
    }

    void sample(boolean rb, double lt, double rt, long now, boolean valid, boolean canFeed) {
        if (!rb) {
            bumperReady = true;
            holding = false;
        } else if (bumperReady && !holding) {
            holding = true;
            pressedAt = now;
        } else if (bumperReady && now - pressedAt >= HOLD_NS) {
            requested = !requested;
            bumperReady = false;
        }
        spinning = requested && valid;
        // Separate press/release thresholds prevent a partial pull from toggling twice.
        if (lt < .2) collectorReady = true;
        if (lt > .5 && collectorReady) {
            collecting = !collecting;
            collectorReady = false;
        }
        if (directFeed) feedReady = true;
        else if (!spinning || !canFeed) feedReady = false;
        else if (rt < .05) feedReady = true;
        feeding = feedReady && rt > .05;
    }

    boolean spinning() { return spinning; }
    boolean collecting() { return collecting; }
    boolean feeding() { return feeding; }
    boolean transportingNectar() { return collecting; }
}
