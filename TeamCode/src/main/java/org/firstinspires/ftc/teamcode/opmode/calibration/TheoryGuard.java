package org.firstinspires.ftc.teamcode.opmode.calibration;

// All times except Limelight's SDK age are local monotonic milliseconds.
final class TheoryGuard {
    static final long MAX_GAP_MS = 200;
    private long lastLoop, lastPacket;
    private int driver, sequence;
    private boolean activeInput;
    private volatile String fault;

    void arm(long now, int driver, int sequence) {
        this.driver = driver;
        this.sequence = sequence;
        lastLoop = lastPacket = now;
    }

    // SDK 12 resends a held non-neutral stick/trigger with new packet numbers,
    // but may suppress idle packets. The gamepad event timestamp is NOT a heartbeat.
    synchronized String sample(long now, int id, int seq, boolean active) {
        String reason = timingFault(now);
        if (reason != null) return reason;
        if (id < 0 || id != driver) return "GAMEPAD_1_LOST_OR_CHANGED";
        lastLoop = now;
        int advance = (seq - sequence) & 0xffff;
        if (advance != 0 && (advance < 0x8000 || !activeInput)) {
            lastPacket = now;
            sequence = seq;
        }
        activeInput = active;
        return timingFault(now);
    }

    synchronized String timingFault(long now) {
        if (now - lastLoop >= MAX_GAP_MS) return "LOOP_STALL";
        if (activeInput && now - lastPacket >= MAX_GAP_MS) return "GAMEPAD_1_STALE";
        return null;
    }

    static String linkFault(boolean peer, long cameraAgeMs) {
        if (!peer) return "DRIVER_STATION_DISCONNECTED";
        if (cameraAgeMs < 0 || cameraAgeMs > 250) return "LIMELIGHT_DATA_STALE";
        return null;
    }

    synchronized boolean trip(String reason) {
        if (fault != null) return false;
        fault = reason;
        return true;
    }

    String fault() { return fault; }

    synchronized String timing(long now) {
        return " seq=" + sequence + " packetAgeMs=" + (now - lastPacket)
                + " loopAgeMs=" + (now - lastLoop) + " activeInput=" + activeInput;
    }
}
