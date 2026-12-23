package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.ShotDetector;
import org.firstinspires.ftc.teamcode.training.ShotLog;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.nio.file.StandardOpenOption;

// Synthetic fixtures only. Never write to the Hub journal.
public final class ShotLabCheck {
    private static Shot shot(double range, double speed) {
        Shot s = Shot.create();
        s.wheel = Shot.Wheel.POLLEN;
        s.alliance = "RED";
        s.cell = "Audience";
        s.source = "JOURNAL_TEST_FIXTURE";
        s.timeMs = 1234;
        s.outcome = Shot.Outcome.SUCCESS;
        s.upConfirmed = true;
        s.rangeIn = range;
        s.targetFps = speed;
        s.measuredFps = speed;
        s.aimErrorDeg = 0.0;
        return s;
    }

    public static void main(String[] args) throws Exception {
        HiveAim aim = new HiveAim();
        aim.update(new Pose2D(DistanceUnit.INCH, 20, -63.25, AngleUnit.DEGREES, 90), Robot.Alliance.RED);
        assert Math.abs(aim.rangeIn(true) - 54) < 1e-6;
        assert Math.abs(aim.rangeIn(false) - 46) < 1e-6;
        assert Math.abs(Turret.idealBallMMPS(1000, 0, 45) - Math.sqrt(9.81) * 1000) < .01;
        ShotDetector pollen = new ShotDetector(), nectar = new ShotDetector();
        assert !pollen.sample(0, true, false, 2800, 2800);
        assert !pollen.sample(30, true, false, 2800, 2400);
        assert !pollen.sample(60, true, true, 2800, 2790);
        assert !nectar.sample(60, true, true, 1100, 1100);
        assert pollen.sample(90, true, true, 2800, 2500);
        assert nectar.sample(90, true, false, 1100, 980);
        assert !pollen.sample(120, true, true, 2800, 2000);
        assert !pollen.sample(240, true, true, 2800, 2790);
        assert !pollen.sample(270, true, true, 2800, 2500);
        assert !pollen.sample(350, true, true, 2800, 2750);
        assert pollen.sample(380, true, true, 2800, 2450);
        assert !pollen.sample(410, false, true, 2800, 0);
        assert !pollen.sample(430, true, true, 2800, 2800);
        assert !pollen.sample(460, true, true, 2500, 2500);
        assert !pollen.sample(480, true, true, 2500, Double.NaN);
        assert !pollen.sample(500, true, true, 2500, 2500);
        assert !pollen.sample(800, true, true, 2500, 2000); // gap, not impact

        File file = File.createTempFile("lab-synthetic-", ".jsonl", new File("TeamCode/build/tmp"));
        ShotLog log = new ShotLog(file);
        Shot.Wheel wheel = Shot.Wheel.POLLEN;
        assert Double.isNaN(log.fit(wheel).predict(48));
        for (int i = 0; i < 5; i++) log.append(shot(48, 40));
        assert Double.isNaN(log.fit(wheel).predict(48)); // one speed isn't a width
        for (int i = 0; i < 5; i++) log.append(shot(48, 44));
        assert Double.isNaN(log.fit(wheel).predict(48)); // do not bridge untested speed
        for (int i = 0; i < 5; i++) log.append(shot(48, 42));
        ShotCurve curve = log.fit(wheel);
        assert curve.predict(48) == 42 && curve.at(48).bands.get(0)[2] == 4;
        assert curve.at(48).trials.get(0).low > .5 && curve.at(48).trials.get(0).low < .6;
        assert curve.recommendedRPM(48, 0, .5, .02, 6000) == 2125;
        assert curve.recommendedRPM(48, 0, 0, .02, 6000) == 2100;
        assert Double.isNaN(curve.recommendedRPM(48, 5, 0, .02, 6000));
        assert Double.isNaN(curve.recommendedRPM(48, 0, 0, .02, 2000));
        assert Double.isNaN(curve.predict(54)) && Double.isNaN(curve.predict(Double.NaN));
        assert Double.isNaN(log.fit(Shot.Wheel.NECTAR).predict(48));
        String id = log.get(10).id;
        log.label(10, Shot.Outcome.FAILURE, Shot.Note.SHORT, true);
        assert Double.isNaN(log.fit(wheel).predict(48));
        log = new ShotLog(file);
        assert log.size() == 15 && log.get(10).id.equals(id) && log.get(10).note == Shot.Note.SHORT;
        log.label(10, Shot.Outcome.UNKNOWN, Shot.Note.LONG, true);
        assert log.fit(wheel).at(48).eligible == 14;
        log.label(10, Shot.Outcome.SUCCESS, Shot.Note.SETTLED, true);
        assert log.fit(wheel).predict(48) == 42;
        Shot off = shot(48, 42);
        off.aimErrorDeg = 6.0;
        off.outcome = Shot.Outcome.FAILURE;
        off.note = Shot.Note.OFF_AXIS;
        log.append(off);
        assert log.fit(wheel).at(48).failures == 1 && log.fit(wheel).at(48).eligible == 15;
        Shot pending = shot(48, 42);
        pending.upConfirmed = false;
        assert !pending.usable();
        pending.upConfirmed = true;
        pending.measuredFps = 12.0;
        assert !pending.usable();

        for (int r = 54; r <= 78; r += 6) {
            for (int i = 0; i < 5; i++) {
                log.append(shot(r, 40 + (r - 48) / 3));
                log.append(shot(r, 42 + (r - 48) / 3));
            }
        }
        File html = new File("TeamCode/build/tmp/shot-lab-synthetic.html");
        String template = Files.readString(Paths.get("TeamCode/src/main/assets/shot-lab.html"));
        log.export(html, template.replace("<h1>", "<h1>SYNTHETIC EXAMPLE · "),
                log.fit(wheel), log.fit(Shot.Wheel.NECTAR));
        String page = Files.readString(html.toPath());
        assert !page.contains("/*SHOT_DATA*/") && page.contains(id) && page.contains("OFF_AXIS");
        Files.writeString(file.toPath(), "\n{broken", StandardOpenOption.APPEND);
        log = new ShotLog(file);
        assert log.unreadable() == 1 && log.size() == 66;
        Files.delete(file.toPath());
        System.out.println("Shot Lab checks passed");
    }
}
