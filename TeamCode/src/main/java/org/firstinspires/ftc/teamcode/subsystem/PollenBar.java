package org.firstinspires.ftc.teamcode.subsystem;

import android.content.SharedPreferences;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;

/** Optional positional bar. No motion on construction. */
public final class PollenBar {
    public static final String NAME = "shooterRot1";
    private static final double UP = 0.10, DOWN = 0.43;
    private final Servo servo;
    private final SharedPreferences store;
    private double up, down;
    private boolean released;
    private double last = Double.NaN;

    public PollenBar(HardwareMap map) {
        // Keep pre-calibration experiments separate from the tested MINI endpoints.
        this(findBar(map), map.appContext.getSharedPreferences("pollen-bar-" + NAME + "-CH1-mini-v1", 0));
    }

    private static Servo findBar(HardwareMap map) {
        Servo candidate = map.tryGet(Servo.class, NAME);
        return candidate != null && candidate.getPortNumber() == 1
                && onControlHub(map, candidate.getController()) ? candidate : null;
    }

    PollenBar(Servo servo, SharedPreferences store) {
        this.servo = servo;
        this.store = store;
        double savedUp = store.getFloat("up", -1);
        double savedDown = store.getFloat("down", -1);
        boolean saved = validPair(savedUp, savedDown);
        up = saved ? savedUp : UP;
        down = saved ? savedDown : DOWN;
    }

    public static boolean onControlHub(HardwareMap map, ServoController controller) {
        for (LynxModule module : map.getAll(LynxModule.class)) {
            if (module.isParent() && module.getSerialNumber().isEmbedded()
                    && module.getConnectionInfo().equals(controller.getConnectionInfo())) return true;
        }
        return false;
    }

    public boolean matches(Servo candidate) { return available() && servo == candidate; }
    public boolean available() { return servo != null; }
    public double up() { return up; }
    public double down() { return down; }
    public static boolean valid(double position) { return position >= 0 && position <= 1; }
    public static boolean validPair(double up, double down) {
        return valid(up) && valid(down) && Math.abs(up - down) >= .004;
    }

    public boolean save(double up, double down) {
        if (!available() || !validPair(up, down)) return false;
        if (!store.edit().putFloat("up", (float) up).putFloat("down", (float) down).commit()) return false;
        this.up = up;
        this.down = down;
        return true;
    }

    public void command(double position) {
        if (available() && valid(position) && last != position) {
            servo.setPosition(position);
            last = position;
        }
    }

    public String drive(boolean b) {
        if (!available()) return "Check " + NAME + " on Control Hub 1";
        if (!validPair(up, down)) return "Run Pollen Bar Calibration first";
        if (!b) released = true;
        boolean lower = released && b;
        command(lower ? down : up);
        return lower ? "DOWN (B)" : "UP | hold B for DOWN";
    }
}
