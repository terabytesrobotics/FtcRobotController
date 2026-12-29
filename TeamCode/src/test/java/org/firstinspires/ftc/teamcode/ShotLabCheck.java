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

    private static void continuous() {
        Shot.Wheel w=Shot.Wheel.POLLEN;
        var samples=new java.util.ArrayList<Shot>();
        for (int i=0;i<8;i++) {
            samples.add(shot(44.9,40.9));
            Shot miss=shot(45.1,41.1);
            miss.outcome=Shot.Outcome.FAILURE;
            samples.add(miss);
        }
        ShotCurve c=ShotCurve.fit(samples,w);
        var center=c.estimate(45,41);
        assert center.attempts==16 && center.makes==8 && Math.abs(center.probability-.5)<1e-8;
        assert c.estimate(44.9,40.9).probability>center.probability;
        assert c.estimate(45.1,41.1).probability<center.probability;
        assert Math.abs(c.estimate(44.999,40.999).probability-c.estimate(45.001,41.001).probability)<.001;
        assert c.estimate(51,41)==null && c.estimate(45,44)==null;
        assert Double.isNaN(c.predict(45));
        samples.clear();
        for(int i=0;i<12;i++){
            for(double v:new double[]{38,39,40,42,43,44})samples.add(shot(45,v));
            Shot miss=shot(45,41);
            miss.outcome=Shot.Outcome.FAILURE;
            samples.add(miss);
        }
        c=ShotCurve.fit(samples,w);
        var row=c.at(45);
        assert row.bands.size()==2 && !row.contains(41) && row.contains(c.predict(45));
        assert !row.contains(37.99) && !row.contains(44.01);
        assert Double.isNaN(c.predict(50)) && Double.isNaN(c.trainingBaseline(50));
        assert c.chartRows().stream().anyMatch(r->r.range==45 && r.target.equals(row.target));
        System.out.println("Continuous distance/speed, misses, disjoint bands and fallback passed");
    }

    public static void main(String[] args) throws Exception {
        continuous();
        if(args.length>0) {
            ShotLog saved=new ShotLog(new File(args[0]));
            System.out.println("Rows: "+saved.size()+" recalculated: "+saved.snapshot().stream()
                    .filter(s->s.originalRangeIn!=null).count()+" usable: "+saved.snapshot().stream()
                    .filter(Shot::usable).count());
            ShotCurve fit=saved.fit(Shot.Wheel.POLLEN);
            if (args.length>1) {
                File report=new File(args[1]);
                if (report.exists()) throw new IllegalArgumentException("Choose a new report path");
                saved.export(report,Files.readString(Paths.get("TeamCode/src/main/assets/shot-lab.html")),
                        fit,saved.fit(Shot.Wheel.NECTAR));
            }
            for(var r:fit.chartRows())System.out.printf("%.0f in: %.2f fps %.1f%% [%.0f,%.0f] %d/%d mass %.1f target %s seed %s%n",
                    r.range,r.best.speed,r.best.probability*100,r.best.low*100,r.best.high*100,r.best.makes,
                    r.best.attempts,r.best.weight,r.target,r.trainingSeed);
        }
        var edges=ShotCurve.fit(java.util.List.of(shot(19.99,40),shot(20,42),shot(20.99,42),
                shot(21,44),shot(78,46),shot(80,46),shot(80.01,46)),Shot.Wheel.POLLEN);
        assert edges.at(20).eligible==3 && edges.at(21).eligible==3;
        assert edges.at(80).eligible==2 && edges.trainingBaseline(80)==46;
        assert !shot(19.99,42).usable() && !shot(80.01,46).usable();
        assert Double.isNaN(edges.trainingBaseline(19.99)) && Double.isNaN(edges.trainingBaseline(80.01));
        HiveAim aim = new HiveAim();
        aim.update(new Pose2D(DistanceUnit.INCH, 20, -62, AngleUnit.DEGREES, 90), Robot.Alliance.RED);
        assert Math.abs(aim.rangeIn(true) - 46) < 1e-6;
        assert Math.abs(aim.rangeIn(false) - 54) < 1e-6;
        assert Math.abs(Turret.idealBallMMPS(1000, 0, 45) - Math.sqrt(9.81) * 1000) < .01;
        ShotDetector pollen = new ShotDetector(Shot.Wheel.POLLEN), nectar = new ShotDetector(Shot.Wheel.NECTAR);
        // Processing with the flywheels off, spin-up and empty steady running.
        assert !pollen.sample(0, false, 2800, 2200, 6);
        assert !pollen.sample(40, true, 2800, 2100, 7);
        for (int ms = 80; ms <= 400; ms += 40) {
            assert !pollen.sample(ms, true, 2800, 2800, 2);
            assert !nectar.sample(ms, true, 1100, 1100, 1);
        }
        // Current alone never counts. Nectar still requires both channels.
        assert !pollen.sample(440, true, 2800, 2800, 5);
        assert !nectar.sample(440, true, 1100, 940, 1);
        for (int ms = 480; ms <= 800; ms += 40) {
            assert !pollen.sample(ms, true, 2800, 2800, 2);
            assert !nectar.sample(ms, true, 1100, 1100, 1);
        }
        // Pollen: two low samples, no current rise. Nectar: current first.
        assert !pollen.sample(830, true, 2800, 2650, 2);
        assert pollen.sample(860, true, 2800, 2500, 2);
        assert !pollen.sample(890, true, 2800, 2550, 4);
        assert pollen.preDipRpm() == 2800 && pollen.preDipMs() == 800;
        assert !nectar.sample(840, true, 1100, 1100, 3);
        assert nectar.sample(880, true, 1100, 950, 1);
        for (int ms = 920; ms <= 1200; ms += 40)
            assert !pollen.sample(ms, true, 2800, 2100, 6); // sustained load, no double count
        for (int ms = 1240; ms <= 1360; ms += 40)
            assert !pollen.sample(ms, true, 2800, 2800, 2);
        assert !pollen.sample(1400, true, 2800, 2400, 4);
        assert pollen.sample(1420, true, 2800, 2400, 4);
        for (int ms = 1440; ms <= 1560; ms += 40)
            assert !pollen.sample(ms, true, 2800, 2800, 2);
        assert !pollen.sample(1600, true, 2800, 2400, 4);
        assert !pollen.sample(1640, true, 2800, 2400, 4); // refractory
        for (int fault = 0; fault < 5; fault++) {
            ShotDetector sensor = new ShotDetector(Shot.Wheel.NECTAR);
            for (int ms = 0; ms <= 120; ms += 40)
                assert !sensor.sample(ms, true, 2800, 2800, 2);
            assert !sensor.sample(fault == 0 ? 350 : 160, fault != 1, fault == 2 ? 2750 : 2800,
                    fault == 3 ? Double.NaN : 2400, fault == 4 ? Double.NaN : 5);
        }

        // Pollen: isolated glitch, high-current noise, then a shallow two-sample load.
        for (int ms = 1700; ms <= 1900; ms += 40)
            assert !pollen.sample(ms, true, 2835, 2829, 2);
        assert !pollen.sample(1940, true, 2835, 2450, 5);
        for (int ms = 1980; ms <= 2100; ms += 40)
            assert !pollen.sample(ms, true, 2835, 2829, 5);
        assert !pollen.sample(2140, true, 2835, 2743, 2);
        assert !pollen.sample(2180, true, 2835, 2700, Double.NaN);
        assert pollen.sample(2220, true, 2835, 2657, Double.NaN);
        assert pollen.preDipRpm() == 2743 && pollen.preDipMs() == 2140;
        // Recorded shallow pollen loads: 2700 followed by a partial rebound.
        for (int ms = 2300; ms <= 2500; ms += 40)
            assert !pollen.sample(ms, true, 2835, 2800, 2);
        assert !pollen.sample(2540, true, 2835, 2700, 4.7);
        assert pollen.sample(2580, true, 2835, 2743, 4.8);
        for (int ms = 2620; ms <= 2900; ms += 40)
            assert !pollen.sample(ms, true, 2835, 2800, 2);
        assert !pollen.sample(2940, true, 2835, 2700, 1.4);
        assert !pollen.sample(2980, true, 2835, 2786, 4.2); // recovered, no second low
        for (int fault = 0; fault < 5; fault++) {
            ShotDetector sensor = new ShotDetector(Shot.Wheel.POLLEN);
            for (int ms = 0; ms <= 120; ms += 40)
                assert !sensor.sample(ms, true, 2800, 2800, 2);
            assert !sensor.sample(160, true, 2800, 2500, 5);
            assert !sensor.sample(fault == 0 ? 350 : fault == 4 ? 270 : 200, fault != 1,
                    fault == 2 ? 2750 : 2800, fault == 3 ? Double.NaN : 2500, 5);
        }

        File file = File.createTempFile("lab-synthetic-", ".jsonl", new File("TeamCode/build/tmp"));
        ShotLog log = new ShotLog(file);
        Shot.Wheel wheel = Shot.Wheel.POLLEN;
        assert Double.isNaN(log.fit(wheel).predict(48));
        log.append(shot(48, 40));
        assert Double.isNaN(log.fit(wheel).trainingBaseline(48));
        log.append(shot(48, 40));
        assert log.fit(wheel).trainingBaseline(48) == 40;
        assert Double.isNaN(log.fit(wheel).recommendedRPM(48, 0, 0, .02, 6000));
        assert Double.isNaN(log.fit(wheel).trainingBaseline(54));
        log.label(1, Shot.Outcome.FAILURE, Shot.Note.UNKNOWN, false);
        assert Double.isNaN(log.fit(wheel).trainingBaseline(48));
        log.label(1, Shot.Outcome.SUCCESS, Shot.Note.UNKNOWN, false);
        for (int i = 2; i < 5; i++) log.append(shot(48, 40));
        assert Double.isNaN(log.fit(wheel).predict(48)); // one speed isn't a width
        for (int i = 0; i < 5; i++) log.append(shot(48, 44));
        assert Double.isNaN(log.fit(wheel).predict(48)); // do not bridge untested speed
        for (int i = 0; i < 5; i++) log.append(shot(48, 42));
        ShotCurve curve = log.fit(wheel);
        assert curve.trainingBaseline(48) == curve.predict(48);
        assert curve.predict(48) == 42 && curve.at(48).bands.get(0)[2] == 4;
        assert curve.estimate(48,40).low > .5 && curve.estimate(48,40).low < .6;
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
        assert log.fit(wheel).at(48).failures == 0 && log.fit(wheel).at(48).eligible == 15;
        Shot pending = shot(48, 42);
        pending.outcome = Shot.Outcome.UNKNOWN;
        pending.upConfirmed = false;
        assert !pending.usable();
        pending.outcome = Shot.Outcome.SUCCESS;
        assert pending.usable();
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
