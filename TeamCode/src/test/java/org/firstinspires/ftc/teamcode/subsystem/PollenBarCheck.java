package org.firstinspires.ftc.teamcode.subsystem;

import android.content.SharedPreferences;
import com.qualcomm.robotcore.hardware.Servo;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public final class PollenBarCheck {
    private static SharedPreferences settings(float up, float down) {
        return (SharedPreferences) Proxy.newProxyInstance(PollenBarCheck.class.getClassLoader(),
                new Class<?>[]{SharedPreferences.class}, (proxy, method, args) -> {
                    assert method.getName().equals("getFloat");
                    return args[0].equals("up") ? up : down;
                });
    }

    public static void main(String[] args) {
        List<Double> targets = new ArrayList<>();
        Servo servo = (Servo) Proxy.newProxyInstance(PollenBarCheck.class.getClassLoader(),
                new Class<?>[]{Servo.class}, (proxy, method, values) -> {
                    assert method.getName().equals("setPosition");
                    targets.add((Double) values[0]);
                    return null;
                });
        PollenBar bar = new PollenBar(servo, settings(-1, -1));
        assert targets.isEmpty();
        bar.drive(true); // Held through START must not lower the bar.
        assert targets.equals(Arrays.asList(.10));
        bar.drive(false);
        bar.drive(true);
        bar.drive(true);
        bar.drive(false);
        assert targets.equals(Arrays.asList(.10, .43, .10)) : targets;
        PollenBar partial = new PollenBar(servo, settings(.2f, -1));
        assert partial.up() == .10 && partial.down() == .43;
        PollenBar saved = new PollenBar(servo, settings(.2f, .5f));
        assert saved.up() == .2f && saved.down() == .5f;
        assert !new PollenBar(null, settings(-1, -1)).available();
        System.out.println("Bar INIT, held B at START, UP/DOWN/release, missing hardware and saved pair passed");
    }
}
