package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.training.Shot;

public final class ShotTheoryCheck {
    public static void main(String[] args) {
        HiveAim aim = new HiveAim();
        ShotTheory p = new ShotTheory(true), n = new ShotTheory(false);
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            aim.update(new WallStart(alliance).pose(), alliance);
            p.update(aim);
            n.update(aim);
            assert p.inTravel() && n.inTravel();
            assert Math.abs(p.targetFps() - 42.552) < .001;
            assert Math.abs(n.targetFps() - 42.038) < .001;
            // Forward integrate to the opening to check units independently.
            double v = p.targetFps() * .40 * .3048, angle = Math.toRadians(70);
            double t = Math.hypot(38,24) * .0254 / (v * Math.cos(angle));
            double height = 16 + (v * Math.sin(angle) * t - 4.905 * t * t) / .0254;
            assert Math.abs(height - 59.55) < .001;
            p.adjust(2, false);
            n.adjust(-1, false);
            p.update(aim);
            n.update(aim);
            assert Math.abs(p.targetFps() - 43.552) < .001;
            assert Math.abs(n.targetFps() - 41.538) < .001;
            p.adjust(0, true);
            n.adjust(0, true);
            p.update(aim);
            n.update(aim);
        }
        p.adjust(1, false);
        p.update(aim);
        assert p.targetFps() == p.baselineFps() + .5 && n.offsetFps() == 0;
        Shot event = Shot.create();
        ShotTheory.POLLEN_PITCH_DEG = 65;
        p.recordPrediction(event);
        assert event.elevationDeg == 70 && event.speedTrimFps == .5;
        assert event.theoryFps == p.ballFps() && event.theoryWheelFps == p.baselineFps();
        assert event.measuredFps == null && !event.reviewed;
        ShotTheory.POLLEN_PITCH_DEG = 70;
        p.adjust(-10, false);
        p.update(aim);
        assert p.targetFps() > 38 && p.targetFps() < 38.1;
        p.adjust(-1, false);
        p.update(aim);
        assert p.targetFps() == 0; // 37.55 ft/s is below the minimum.
        p.adjust(-30, false);
        p.update(aim);
        assert p.offsetFps() == -7.5 && p.targetFps() == 0;
        p.adjust(0, true);
        p.update(null);
        assert p.offsetFps() == 0 && p.targetFps() == 0 && !p.inTravel();
        assert p.driverSpeedFps(0) == 0 && p.mode() == ShotTheory.Mode.BLOCKED;
        ShotTheory.POLLEN_PITCH_DEG = 30;
        p.update(aim);
        assert p.targetFps() == 0;
        ShotTheory.POLLEN_PITCH_DEG = 70;
        ShotTheory.POLLEN_BALL_PER_WHEEL = 0;
        p.update(aim);
        assert p.targetFps() == 0;
        ShotTheory.POLLEN_BALL_PER_WHEEL = .40;
        aim.update(new Pose2D(DistanceUnit.INCH, 62,-12,AngleUnit.DEGREES,115), Robot.Alliance.RED);
        p.update(aim);
        n.update(aim);
        assert aim.pollenDegrees() > 60 && p.inTravel() && n.inTravel();
        aim.update(new Pose2D(DistanceUnit.INCH, 62,-12,AngleUnit.DEGREES,105), Robot.Alliance.RED);
        p.update(aim);
        n.update(aim);
        assert !p.inTravel() && n.inTravel();
        aim.update(new Pose2D(DistanceUnit.INCH, 62,-36,AngleUnit.DEGREES,0), Robot.Alliance.RED);
        p.update(aim);
        assert !p.inTravel() && p.targetFps() > 0;
        for (Robot.Alliance side : Robot.Alliance.values()) {
            for (double x : new double[]{-62, -20.01, -20, 0, 20, 20.01, 62}) {
                aim.update(new Pose2D(DistanceUnit.INCH, x, -42, AngleUnit.DEGREES, 180), side);
                for (ShotTheory wheel : new ShotTheory[]{p, n}) {
                    wheel.update(aim);
                    double speed = wheel.driverSpeedFps(x);
                    if (Math.abs(x) <= 20) {
                        assert speed == 25 && wheel.mode() == ShotTheory.Mode.IDLE;
                        Shot idle = Shot.create();
                        wheel.recordPrediction(idle);
                        assert idle.theoryWheelFps == null;
                    } else assert speed >= 38 && speed <= 50;
                }
            }
        }
        aim.update(new Pose2D(DistanceUnit.INCH, 38,-12,AngleUnit.DEGREES,180), Robot.Alliance.RED);
        p.update(aim);
        assert p.targetFps() == 0 && p.driverSpeedFps(38) == 41;
        assert p.mode() == ShotTheory.Mode.FALLBACK && !p.inTravel();
        p.update(aim);
        assert p.mode() == ShotTheory.Mode.BLOCKED && p.targetFps() == 0;
        System.out.println("Wall predictions, trajectory, offsets, invalid inputs, idle strip and fallback passed");
        for (String path : args) replay(path);
    }

    private static void replay(String path) {
        HiveAim aim = new HiveAim();
        ShotTheory p = new ShotTheory(true), n = new ShotTheory(false);
        int poses = 0, idle = 0, fallback = 0;
        try (java.io.BufferedReader reader = new java.io.BufferedReader(new java.io.FileReader(path))) {
            java.util.List<String> headers = java.util.Arrays.asList(reader.readLine().split(","));
            String line;
            while ((line = reader.readLine()) != null) {
                String[] row = line.split(",");
                if (!row[headers.indexOf("wheel")].equals("POLLEN")) continue;
                double x = Double.parseDouble(row[headers.indexOf("xIn")]);
                double y = Double.parseDouble(row[headers.indexOf("yIn")]);
                double h = Double.parseDouble(row[headers.indexOf("headingDeg")]);
                if (!Double.isFinite(x+y+h)) continue;
                aim.update(new Pose2D(DistanceUnit.INCH, x,y,AngleUnit.DEGREES,h),
                        Robot.Alliance.valueOf(row[headers.indexOf("alliance")]));
                poses++;
                for (ShotTheory wheel : new ShotTheory[]{p,n}) {
                    wheel.update(aim);
                    double fps = wheel.driverSpeedFps(x);
                    assert Math.abs(x) <= 20 ? fps == 25 : fps >= 38 && fps <= 50;
                    if (wheel.mode() == ShotTheory.Mode.IDLE) idle++;
                    if (wheel.mode() == ShotTheory.Mode.FALLBACK) fallback++;
                }
            }
        } catch (java.io.IOException e) { throw new AssertionError(e); }
        assert poses > 0;
        System.out.println(poses + " live poses, wheel targets: idle=" + idle + ", fallback=" + fallback);
    }
}
