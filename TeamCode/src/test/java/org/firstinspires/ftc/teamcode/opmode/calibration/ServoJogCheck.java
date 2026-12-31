package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public final class ServoJogCheck {
    public static void main(String[] args) {
        checkHold();
        PollenBarCalibration.Jog jog = new PollenBarCalibration.Jog();
        jog.update(0, false, true, false);
        jog.update(1, true, true, false);
        assert jog.power == 0 : "pressing LB after direction must not start";
        jog.update(2, true, false, false);
        jog.update(3, true, true, false);
        assert jog.power == -.12;
        jog.update(200_000_003L, true, true, false);
        assert jog.power == 0 : "timeout";
        jog.update(400_000_000L, true, true, false);
        assert jog.power == 0 : "no auto-repeat";
        jog.update(410_000_000L, true, false, false);
        jog.update(420_000_000L, true, false, true);
        assert jog.power == .12;
        jog.update(430_000_000L, false, false, true);
        assert jog.power == 0 : "LB release";
        jog.update(440_000_000L, true, false, false);
        jog.update(450_000_000L, true, true, true);
        assert jog.power == 0 : "ambiguous direction";
        jog.update(460_000_000L, true, false, false);
        jog.update(470_000_000L, true, true, false);
        jog.update(480_000_000L, true, false, false);
        assert jog.power == 0 : "direction release";
    }

    private static void checkHold() {
        List<String> events = new ArrayList<>();
        ClassLoader loader = ServoJogCheck.class.getClassLoader();
        ServoControllerEx controller = (ServoControllerEx) Proxy.newProxyInstance(loader,
                new Class<?>[]{ServoControllerEx.class}, (proxy, method, args) -> {
                    assert (int) args[0] == 1;
                    if (method.getName().equals("isServoPwmEnabled")) return true;
                    events.add(method.getName());
                    return null;
                });
        Servo servo = (Servo) Proxy.newProxyInstance(loader, new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("getController")) return controller;
                    if (method.getName().equals("getPortNumber")) return 1;
                    events.add(method.getName() + args[0]);
                    return null;
                });
        PollenBarCalibration.Hold bar = new PollenBarCalibration.Hold();
        assert !bar.active();
        bar.apply(servo, .5);
        bar.apply(servo, .505);
        assert bar.active() && bar.pwm(System.nanoTime()).equals("enabled");
        assert events.toString().equals("[setPosition0.5, setServoPwmEnable, setPosition0.505, setServoPwmEnable]") : events;
        bar.release();
        assert !bar.active() && events.get(4).equals("setServoPwmDisable");
    }
}
