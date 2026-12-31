package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.util.Constants;

// One instance per wheel. Dashboard defaults are provisional, not measured release conditions.
@Config
public final class ShotTheory {
    public static volatile double CELL_CENTER_IN = 59.55;
    public static volatile double POLLEN_PITCH_DEG = 70, NECTAR_PITCH_DEG = 70;
    public static volatile double POLLEN_RELEASE_IN = 16, NECTAR_RELEASE_IN = 16;
    public static volatile double POLLEN_BALL_PER_WHEEL = .40, NECTAR_BALL_PER_WHEEL = .42;

    private static final double MAX_TRIM_FPS = 7.5;
    private static final double IDLE_HALF_WIDTH_IN = 20, IDLE_FPS = 25;
    public enum Mode { THEORY, IDLE, FALLBACK, BLOCKED }
    private Mode mode = Mode.BLOCKED;
    private boolean outsideRange;
    private final boolean pollen;
    private double offset, target;
    private double ball, baseline;
    private double pitch, release, transfer, height;
    private String blocked;
    private boolean inTravel;

    public ShotTheory(boolean pollen) { this.pollen = pollen; }

    public void adjust(int steps, boolean reset) {
        offset = reset ? 0 : Math.max(-MAX_TRIM_FPS,
                Math.min(MAX_TRIM_FPS, offset + steps * Robot.MATCH_STEP_FPS));
    }

    public void update(HiveAim aim) {
        pitch = pollen ? POLLEN_PITCH_DEG : NECTAR_PITCH_DEG;
        release = pollen ? POLLEN_RELEASE_IN : NECTAR_RELEASE_IN;
        transfer = pollen ? POLLEN_BALL_PER_WHEEL : NECTAR_BALL_PER_WHEEL;
        height = CELL_CENTER_IN;
        ball = baseline = Double.NaN;
        outsideRange = false;
        if (aim == null) { block("No live pose"); return; }
        double range = aim.rangeIn(pollen);
        if (!(Double.isFinite(range) && Double.isFinite(height) && pitch > 0 && pitch < 90 && release > 0 && height > release
                && transfer > 0 && transfer <= 1)) { block("Check theory inputs"); return; }
        if (!ShotCurve.inRange(range)) {
            outsideRange = true;
            block("Outside 20-80 in");
            return;
        }
        double ballMmps = Turret.idealBallMMPS(range * Constants.IN_TO_MM,
                (height - release) * Constants.IN_TO_MM, pitch);
        if (!(ballMmps > 0 && Double.isFinite(ballMmps))) { block("Unreachable at pitch"); return; }
        ball = ballMmps / (12 * Constants.IN_TO_MM);
        baseline = ball / transfer;
        double requested = baseline + offset;
        double bearing = pollen ? aim.pollenDegrees() : aim.nectarDegrees();
        if (!(requested >= Robot.MATCH_MIN_FPS && requested <= Robot.MATCH_MAX_FPS)) {
            block("Outside " + Robot.MATCH_MIN_FPS + "-" + Robot.MATCH_MAX_FPS + " ft/s");
        } else {
            blocked = null;
            mode = Mode.THEORY;
            inTravel = Double.isFinite(bearing) && Turret.limitedHeading(bearing) == bearing;
            // Tiny pose changes must not reset FlywheelVelocity's hold filter/integrator.
            if (Math.abs(requested - target) >= .05) target = requested;
        }
    }

    // TeleOp only: keep wheel speed separate from permission to feed a game piece.
    public double driverSpeedFps(double fieldXIn) {
        if (!Double.isFinite(fieldXIn) || (!outsideRange && !Double.isFinite(baseline))) {
            mode = Mode.BLOCKED;
            return 0;
        }
        if (Math.abs(fieldXIn) <= IDLE_HALF_WIDTH_IN) {
            mode = Mode.IDLE;
            return IDLE_FPS;
        }
        if (target > 0) {
            mode = Mode.THEORY;
            return target;
        }
        mode = Mode.FALLBACK;
        double speed = (outsideRange ? Robot.MATCH_DEFAULT_FPS : baseline) + offset;
        return Math.max(Robot.MATCH_MIN_FPS, Math.min(Robot.MATCH_MAX_FPS, speed));
    }

    public Mode mode() { return mode; }

    // Snapshot the actual calculation, not Dashboard values that could have changed since.
    public void recordPrediction(Shot shot) {
        if (mode != Mode.THEORY || target <= 0) return;
        shot.theoryFps = ball;
        shot.theoryWheelFps = baseline;
        shot.speedTrimFps = offset;
        shot.elevationDeg = pitch;
        shot.releaseHeightIn = release;
        shot.transfer = transfer;
        shot.cellCenterHeightIn = height;
    }

    private void block(String reason) { blocked = reason; mode = Mode.BLOCKED; target = 0; inTravel = false; }
    public boolean inTravel() { return inTravel; }
    public String blockedReason() { return blocked; }
    public double targetFps() { return target; }
    public double offsetFps() { return offset; }
    public double ballFps() { return ball; }
    public double baselineFps() { return baseline; }
}
