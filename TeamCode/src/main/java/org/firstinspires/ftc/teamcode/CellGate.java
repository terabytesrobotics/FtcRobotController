package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import static java.lang.Math.*;

/** Fixed wall-start geometry only. Never a localization source or a general field tilt detector. */
public final class CellGate {
    private static final double PITCH = toRadians(45), FORWARD_IN = 7, HEIGHT_IN = 3;
    private static final long FRESH_MS = 120, SETTLE_MS = 250;
    // Apparent tag coordinates from the Red C1 UP sample, not physical opening dimensions.
    private static final double UP_Z_MIN = 42, UP_Z_MAX = 46, UP_X_MIN = 48, UP_X_MAX = 52;
    private final int firstId;
    private int mask, frames;
    private double minHeight, maxHeight, forward, lastStamp = -1, anchor;
    private long lastNewMs = -1, since;
    private boolean open, liveUp;
    private String invalid;
    private int pipeline = -1, seen;
    private long age = -1;
    private double maxRight;
    private String status = "Waiting for camera";

    public CellGate(Robot.Alliance alliance, boolean audience) {
        firstId = alliance == Robot.Alliance.RED ? (audience ? 34 : 30) : (audience ? 38 : 42);
    }

    public boolean open() { return open; }
    public String status() { return open && !liveUp ? "Held UP | " + status : status; }
    public String ids() { return firstId + "-" + (firstId + 3); }
    public int count() { return Integer.bitCount(mask); }
    public double heightIn() { return (minHeight + maxHeight) / 2; }
    public double forwardIn() { return forward; }
    public double minHeightIn() { return count() == 0 ? Double.NaN : minHeight; }
    public double maxHeightIn() { return count() == 0 ? Double.NaN : maxHeight; }
    public double lateralIn() { return count() == 0 ? Double.NaN : maxRight; }
    public long ageMs() { return age; }
    public int pipeline() { return pipeline; }
    public int seen() { return seen; }
    public int frames() { return frames; }

    public void reset() {
        clearFrame();
        block("Waiting for new frames");
        lastNewMs = -1;
        lastStamp = -1;
    }

    public void cameraFault() {
        clearFrame();
        unobserved("Camera read exception");
    }

    // Loss of evidence interrupts acquisition, not the last confirmed state of this CELL.
    private void unobserved(String why) {
        status = why;
        frames = 0;
        liveUp = false;
    }

    private void block(String why) {
        unobserved(why);
        open = false;
    }

    void clearFrame() {
        mask = 0;
        invalid = null;
        seen = 0;
        pipeline = -1;
        age = -1;
        maxRight = 0;
        minHeight = Double.POSITIVE_INFINITY;
        maxHeight = Double.NEGATIVE_INFINITY;
        forward = Double.NaN;
    }

    public void update(long now, LLResult result) {
        clearFrame();
        if (result == null) { unobserved("No camera result"); return; }
        pipeline = result.getPipelineIndex();
        age = result.getStaleness();
        if (!result.isValid()) { unobserved("No valid image targets"); return; }
        for (FiducialResult tag : result.getFiducialResults()) {
            seen++;
            int id = tag.getFiducialId();
            if (id < firstId || id >= firstId + 4) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
            observe(id, p.x, p.y, p.z);
        }
        resolve(now, result.getTimestamp(), age);
    }

    // Limelight camera inches (right, down, optical) -> R (forward, left, up).
    // Robot level at a fixed end wall, lens centered with zero yaw and roll.
    void observe(int id, double right, double down, double optical) {
        if (id < firstId || id >= firstId + 4) return;
        int bit = 1 << (id - firstId);
        double z = HEIGHT_IN + optical * sin(PITCH) - down * cos(PITCH);
        double x = FORWARD_IN + optical * cos(PITCH) + down * sin(PITCH);
        if ((mask & bit) != 0) { invalid = "Duplicate ID"; return; }
        if (!(optical > 0 && Double.isFinite(z) && Double.isFinite(right))) {
            invalid = "Missing 3D pose";
            return;
        }
        maxRight = max(maxRight, abs(right));
        if (abs(right) > 11) invalid = "Lateral exceeds 11 in";
        else if (!(x >= UP_X_MIN && x <= UP_X_MAX)) invalid = "Forward outside 48-52 in";
        mask |= bit;
        minHeight = min(minHeight, z);
        maxHeight = max(maxHeight, z);
        if (invalid == null || !Double.isFinite(forward) || x < UP_X_MIN || x > UP_X_MAX) forward = x;
    }

    // Only distinct advancing camera frames build confidence; re-polling cannot refresh a freeze.
    void resolve(long now, double stamp, long ageMs) {
        age = ageMs;
        if (!(stamp > 0 && Double.isFinite(stamp)) || ageMs < 0 || ageMs > FRESH_MS) {
            unobserved("Stale or missing timestamp"); return;
        }
        if (stamp < lastStamp) unobserved("Camera clock reset");
        if (lastNewMs >= 0 && now - lastNewMs > FRESH_MS) unobserved("Camera frame gap");
        if (stamp == lastStamp) return;
        lastStamp = stamp;
        lastNewMs = now;
        if (count() < 2) { unobserved("Need two target tags"); return; }
        // Fresh conflicting target geometry immediately revokes UP, even during a pulse.
        if (invalid != null) { block(invalid); return; }
        // Provisional tag-center heights, NOT opening heights. Reject intermediate or split rows.
        if (maxHeight - minHeight > 3) { block("Conflicting heights"); return; }
        if (minHeight < UP_Z_MIN || maxHeight > UP_Z_MAX) { block("Height outside 42-46 in"); return; }
        if (frames == 0 || abs(heightIn() - anchor) > 2) {
            frames = 0;
            since = now;
            anchor = heightIn();
        }
        frames++;
        liveUp = frames >= 3 && now - since >= SETTLE_MS;
        if (liveUp) open = true;
        status = liveUp ? "UP estimate" : "Checking stability";
    }
}
