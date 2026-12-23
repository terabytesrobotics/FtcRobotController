package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.lang.reflect.Proxy;

// Standalone JVM check: real SDK poses, in-memory stand-in for Android's preferences.
public final class MatchPoseCheck {
    private static String stored = "";

    private static Pose2D pose(double x, double degrees) {
        return new Pose2D(DistanceUnit.MM, x, -300, AngleUnit.DEGREES, degrees);
    }

    public static void main(String[] args) {
        SharedPreferences store = (SharedPreferences) Proxy.newProxyInstance(
                MatchPoseCheck.class.getClassLoader(),
                new Class<?>[]{SharedPreferences.class, SharedPreferences.Editor.class},
                (proxy, method, values) -> {
                    switch (method.getName()) {
                        case "getString": return stored;
                        case "edit": return proxy;
                        case "putString": stored = (String) values[1]; return proxy;
                        case "apply": return null;
                        default: throw new UnsupportedOperationException(method.getName());
                    }
                });
        MatchPose auto = new MatchPose(store, "RED");
        auto.observe(pose(0, 0), 1000);
        assert !auto.trusted() && stored.isEmpty();
        auto.confirmLive(pose(0, 0), 1000);
        auto.observe(pose(600, 179), 2000);
        MatchPose tele = new MatchPose(store, "RED");
        tele.observe(pose(750, 160), 3000);
        assert !tele.trusted();
        assert tele.candidate(3000).getX(DistanceUnit.MM) == 600;
        assert new MatchPose(store, "BLUE").candidate(3000) == null;
        assert tele.candidate(1999) == null && tele.candidate(152001) == null;
        tele.verifyNextRead(tele.candidate(3000));
        tele.observe(pose(0, 0), 3100);
        assert !tele.trusted();
        tele.verifyNextRead(tele.candidate(3200));
        tele.observe(pose(601, -179), 3200);
        assert tele.trusted();
        String good = stored;
        tele.observe(pose(Double.NaN, 0), 4300);
        assert !tele.trusted() && good.equals(stored);
        tele.observe(pose(600, 0), 4400);
        assert !tele.trusted();
        tele.confirmLive(pose(600, 0), 4400);
        good = stored;
        tele.observe(pose(0, 0), 4410);
        assert !tele.trusted() && good.equals(stored);
        tele.confirmLive(pose(600, 0), 4500);
        good = stored;
        tele.invalidate("sensor fault");
        tele.save(pose(0, 0), 5100);
        assert !tele.trusted() && good.equals(stored);
        stored = "RED,5000,NaN,0,0";
        assert new MatchPose(store, "RED").candidate(5100) == null;
        stored = "RED,5000,bad,0,0";
        assert new MatchPose(store, "RED").candidate(5100) == null;
        MatchPose.REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = "BLUE,12,-12,90";
        assert tele.reference() == null;
        MatchPose.REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = "RED,100,-12,90";
        assert tele.reference() == null;
        MatchPose.REFERENCE_ALLIANCE_X_IN_Y_IN_DEG = "RED,12,-12,90";
        assert Math.abs(tele.reference().getX(DistanceUnit.MM) - 304.8) < .001;
        System.out.println("MatchPose checks passed");
    }
}
