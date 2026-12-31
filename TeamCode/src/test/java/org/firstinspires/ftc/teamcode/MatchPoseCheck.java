package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.opmode.competition.BlueAuto;
import org.firstinspires.ftc.teamcode.opmode.competition.BlueTeleOp;
import org.firstinspires.ftc.teamcode.opmode.competition.RedAuto;
import org.firstinspires.ftc.teamcode.opmode.competition.RedTeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

// Standalone JVM check: real SDK poses, in-memory stand-in for Android's preferences.
public final class MatchPoseCheck {
    private static String stored = "";

    private static Pose2D pose(double x, double degrees) {
        return new Pose2D(DistanceUnit.MM, x, -300, AngleUnit.DEGREES, degrees);
    }

    public static void main(String[] args) {
        assert RedAuto.class.getAnnotation(Autonomous.class).preselectTeleOp()
                .equals(RedTeleOp.class.getAnnotation(TeleOp.class).name());
        assert BlueAuto.class.getAnnotation(Autonomous.class).preselectTeleOp()
                .equals(BlueTeleOp.class.getAnnotation(TeleOp.class).name());
        for (int direction : new int[]{1, -1}) {
            double speed = Robot.nextMatchSpeedFps(Robot.MATCH_DEFAULT_FPS, 0);
            assert speed == 41;
            int stepsToLimit = direction > 0 ? 18 : 6;
            for (int press=1; press<=20; press++) {
                speed = Robot.nextMatchSpeedFps(speed, direction);
                assert speed == 41 + direction * Math.min(stepsToLimit, press) * .5;
                assert Robot.nextMatchSpeedFps(speed, 0) == speed;
            }
            assert speed == (direction > 0 ? 50 : 38);
            for (int press=1; press<=stepsToLimit; press++) speed = Robot.nextMatchSpeedFps(speed, -direction);
            assert speed == 41;
        }
        System.out.println("Alliance preselection and manual match speed steps, limits and reversal passed");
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
        Pose2D redStart = new WallStart(Robot.Alliance.RED).pose();
        MatchPose init = new MatchPose(store, "RED");
        int[] writes = {0};
        java.util.function.Predicate<Pose2D> seed = p -> {
            writes[0]++;
            assert Math.abs(p.getX(DistanceUnit.INCH) - 62) < .001;
            assert Math.abs(p.getY(DistanceUnit.INCH) + 36) < .001;
            assert Math.abs(p.getHeading(AngleUnit.DEGREES)) == 180;
            return true;
        };
        assert init.initializeAuto(redStart, null, seed).contains("Waiting for Pinpoint");
        assert writes[0] == 0;
        assert init.initializeAuto(redStart, pose(0, 0), seed).contains("Waiting for live");
        Pose2D readback = new Pose2D(DistanceUnit.INCH, 62, -36, AngleUnit.DEGREES, -180);
        assert init.initializeAuto(redStart, readback, seed).contains("matches");
        assert init.autoReady(redStart, readback);
        assert !init.autoReady(redStart, null) && !init.autoReady(redStart, pose(0, 0));
        assert init.initializeAuto(redStart, null, seed).contains("Waiting for live");
        assert init.initializeAuto(redStart, pose(0, 0), seed).contains("differs");
        assert writes[0] == 1;
        MatchPose failed = new MatchPose(store, "RED");
        assert failed.initializeAuto(redStart, readback, p -> false).contains("failed");
        assert failed.initializeAuto(redStart, readback, seed).contains("failed");
        assert !failed.autoReady(redStart, readback);
        assert writes[0] == 1;
        assert new MatchPose(store, "RED").initializeAuto(redStart, readback, seed).contains("Waiting for live");
        assert writes[0] == 2;
        System.out.println("Fixed RED AUTO start: delayed ready, one write, readback, movement, failure and re-init passed");
        MatchPose auto = new MatchPose(store, "RED");
        Map<String, Object> report = new HashMap<>();
        Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(MatchPoseCheck.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, method, values) -> {
                    report.put((String) values[0], values[1]);
                    return null;
                });
        auto.checkpoint(pose(600, 179), 2000, true);
        MatchPose tele = new MatchPose(store, "RED");
        tele.observe(pose(854, -179), 10000, .02);
        tele.report(telemetry, 10000);
        assert "8.0 s | 10.0 in | +2.0 deg".equals(report.get("Localization / Handoff"));
        assert tele.candidate(10000).getX(DistanceUnit.MM) == 600;
        assert new MatchPose(store, "BLUE").candidate(10000) == null;
        assert tele.candidate(1999) == null && tele.candidate(152001) == null;

        // A startling but finite sample remains usable. The previous mode's recovery point stays frozen.
        Pose2D jump = pose(2400, 179);
        assert MatchPose.finite(jump);
        tele.observe(jump, 10020, .02);
        tele.checkpoint(jump, 10020, false);
        tele.report(telemetry, 10020);
        assert report.get("Localization / Last warning").toString().contains("Outside field");
        assert (double) report.get("Localization / Translation speed (in/s)") > 120;
        assert (double) report.get("Localization / Heading delta (deg)") == -2;
        assert "8.0 s | 10.0 in | +2.0 deg".equals(report.get("Localization / Handoff"));
        assert tele.candidate(10020).getX(DistanceUnit.MM) == 600;
        assert new MatchPose(store, "RED").candidate(10020).getX(DistanceUnit.MM) == 2400;

        String good = stored;
        for (Robot.Alliance side : Robot.Alliance.values()) {
            for (PreloadAuto.Plan plan : PreloadAuto.Plan.values()) {
                PreloadAuto routine = new PreloadAuto(side, plan);
                MatchPose fromAuto = new MatchPose(store, side.name());
                fromAuto.initializeAuto(routine.start, pose(0, 0), p -> true);
                assert fromAuto.autoReady(routine.start, routine.start);
                Pose2D end = plan == PreloadAuto.Plan.UP ? routine.start : routine.park;
                fromAuto.checkpoint(end, 30000, true);
                MatchPose next = new MatchPose(store, side.name());
                assert next.candidate(38000) != null;
                next.observe(end, 38000, .02);
                next.report(telemetry, 38000);
                assert "8.0 s | 0.0 in | +0.0 deg".equals(report.get("Localization / Handoff"));
            }
        }
        stored = good;
        assert !MatchPose.finite(pose(Double.NaN, 0));
        assert !MatchPose.finite(pose(Double.POSITIVE_INFINITY, 0));
        tele.checkpoint(null, 12000, true);
        tele.checkpoint(pose(Double.NaN, 0), 12000, true);
        assert good.equals(stored);
        tele.resetDelta();
        tele.observe(pose(800, 10), 12100, .02);
        tele.report(telemetry, 12100);
        assert (double) report.get("Localization / Position delta (in)") == 0;
        tele.checkpoint(pose(800, 10), 12100, true);
        assert new MatchPose(store, "RED").candidate(12100).getX(DistanceUnit.MM) == 800;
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
