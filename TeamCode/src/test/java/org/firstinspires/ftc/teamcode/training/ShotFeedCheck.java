package org.firstinspires.ftc.teamcode.training;

import com.google.gson.Gson;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.StandardOpenOption;

// Host fixtures only. Exercise the recorder's time window without constructing any SDK hardware.
public final class ShotFeedCheck {
    private static void runFilters() throws Exception {
        File dir = Files.createTempDirectory("follow-").toFile();
        dir.deleteOnExit();
        File file = new File(dir,"shots.jsonl");
        file.deleteOnExit();
        long start=1798503000000L;
        for (long dt:new long[]{0,1000,294000,600000}) {
            Shot shot=Shot.create();
            shot.timeMs=start+dt;
            shot.wheel=Shot.Wheel.POLLEN;
            shot.rangeIn=42.0;
            shot.aimErrorDeg=0.0;
            shot.targetFps=shot.measuredFps=42.0;
            if (dt<=1000) shot.outcome=Shot.Outcome.SUCCESS;
            Files.writeString(file.toPath(),new Gson().toJson(shot)+"\n",StandardOpenOption.CREATE,StandardOpenOption.APPEND);
        }
        File detector=new File(dir,"detector-"+(start+290000)+"-123.csv");
        assert detector.createNewFile();
        detector.deleteOnExit();
        var saved=new java.util.HashSet<String>();
        var log=new ShotLog(file,dir);
        String id=log.get(0).runId;
        assert id.equals(log.get(1).runId) && !id.equals(log.get(2).runId);
        assert !log.get(2).runId.equals(log.get(3).runId);
        assert !log.selectRun(id,false,0);
        log.enableRunSelection(saved,ids->{saved.clear(); saved.addAll(ids);});
        var pollen=Shot.Wheel.POLLEN;
        assert log.fit(pollen).trainingBaseline(42)==42;
        String raw=Files.readString(file.toPath());
        log.setSpinning(true);
        assert !log.selectRun(id,false,0);
        log.setSpinning(false);
        assert log.selectRun(id,false,0) && log.labels()==1 && saved.contains(id);
        assert !log.selectRun(id,true,0) && log.size()==4;
        assert raw.equals(Files.readString(file.toPath()));
        assert Double.isNaN(log.fit(pollen).trainingBaseline(42));
        assert new ShotLog(file).fit(pollen).trainingBaseline(42)==42;
        log=new ShotLog(file,dir);
        log.enableRunSelection(saved,ids->{saved.clear(); saved.addAll(ids);});
        log.label(0,Shot.Outcome.FAILURE,Shot.Note.UNKNOWN,true);
        assert !log.included(log.get(0)) && log.learningRows().size()==2;
        assert log.selectRun(id,true,log.revision()) && saved.isEmpty();
        assert log.fit(pollen).at(42).failures==1;
        Shot fresh=Shot.create();
        fresh.timeMs=start+603000;
        fresh.wheel=pollen;
        log.append(fresh);
        assert !log.selectRun(fresh.runId,false,log.revision());
        assert new ShotLog(file,dir).get(4).runId.equals(fresh.runId);
        System.out.println("Run filter, legacy boundaries, persistence, corrections and lock passed");
    }

    private static void quadrants() throws Exception {
        File file = File.createTempFile("quadrant-check-", ".jsonl");
        file.deleteOnExit();
        ShotLog log = new ShotLog(file);
        var pollen = Shot.Wheel.POLLEN;
        var local = new ShotAdvisor.Target(pollen, "RED", "Audience",20,-12,4,0,46.75);
        var targets = java.util.List.of(local);
        var seed = ShotAdvisor.choose(log.snapshot(),targets);
        assert seed.xIn>0 && seed.yIn<0 && seed.rangeIn==36;
        for (int i=0;i<10;i++) {
            int sx=(i&1)==0?-1:1, sy=(i&2)==0?1:-1;
            Shot s=Shot.create();
            s.source="JOURNAL_TEST_FIXTURE";
            s.timeMs=1000+i;
            s.wheel=pollen;
            s.cell=sx==1?"Audience":"Non-audience";
            s.alliance=sy==1?"BLUE":"RED";
            s.rangeIn=36.0;
            s.measuredFps=s.targetFps=i<5?46:44;
            s.aimErrorDeg=0.0;
            // Nonzero lateral offset: build each physical chassis from the same reflected pivot.
            double angle=Math.toRadians(45);
            double ux=sx*Math.cos(angle), uy=sy*Math.sin(angle);
            s.headingDeg=Math.toDegrees(Math.atan2(-uy,-ux));
            s.pivotForwardIn=4;
            s.pivotLeftIn=2;
            s.xIn=sx*20+40*ux-2*uy;
            s.yIn=sy*12+40*uy+2*ux;
            double[] pivot=ShotAdvisor.canonicalPivot(s);
            assert Math.abs(pivot[0]-(20+36*Math.cos(angle)))<1e-8;
            assert Math.abs(pivot[1]-(12+36*Math.sin(angle)))<1e-8;
            log.append(s);
            if (i==0) {
                // Pending in BLUE non-audience reserves the RED audience equivalent, even at other speeds.
                var next=ShotAdvisor.choose(log.snapshot(),targets);
                assert next.rangeIn!=36;
                assert next.xIn>0 && next.yIn<0;
                assert log.fit(pollen).at(36).eligible==0;
                log.label(0,Shot.Outcome.UNKNOWN,Shot.Note.UNKNOWN,false);
                assert ShotAdvisor.choose(log.snapshot(),targets).rangeIn==36;
            }
            log.label(i,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
            if (i==0) {
                var seen=ShotAdvisor.choose(log.snapshot(),targets);
                assert seen.nearby==1 && seen.makes==1;
            }
        }
        assert log.fit(pollen).predict(36)==45;
        assert log.fit(pollen).at(36).eligible==10;
        assert log.fit(Shot.Wheel.NECTAR).chartRows().isEmpty();
        log.label(0,Shot.Outcome.FAILURE,Shot.Note.HIGH,true);
        assert Double.isNaN(log.fit(pollen).predict(36));
        var reopened=ShotAdvisor.choose(log.snapshot(),targets);
        assert reopened.rangeIn==36 && reopened.speedFps==46 && reopened.makes==4;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.WRONG_CELL,true);
        assert log.fit(pollen).at(36).eligible==9;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        log=new ShotLog(file);
        assert log.size()==10 && log.fit(pollen).predict(36)==45;
        Shot cross=Shot.create();
        cross.cell="Non-audience"; cross.alliance="BLUE";
        cross.headingDeg=0.0; cross.xIn=-45.0; cross.yIn=-10.0;
        assert ShotAdvisor.canonicalPivot(cross)[1]==-10; // Not abs(y).
        cross.cell=null;
        assert ShotAdvisor.canonicalPivot(cross)==null;
        System.out.println("Quadrants: four physical transforms, pivot, pending, pooling, corrections and replay passed");
    }

    private static void pollenSpeedWindow() throws Exception {
        for (int fault = 0; fault < 6; fault++) {
            ShotRecorder recorder = new ShotRecorder(Shot.Wheel.POLLEN);
            Shot s = Shot.create();
            s.timeMs = 1234;
            s.wheel = Shot.Wheel.POLLEN;
            s.rangeIn = 48.0;
            s.aimErrorDeg = 0.0;
            s.targetRpm = 2800;
            s.targetFps = 46;
            s.measuredFps = 44.5;
            s.measuredRpm = 44.5 * 2800 / 46;
            s.outcome = Shot.Outcome.SUCCESS;
            for (int ms = 0; ms <= 400; ms += 50) {
                if (fault == 1 && (ms == 150 || ms == 200)) continue;
                double fps = ms == 100 ? 45.5 : ms == 250 ? 46.5 : ms >= 350 ? 43 : 46;
                if (fault == 2 && ms == 200) fps = 35;
                if (fault == 3 && ms == 200) fps = Double.NaN;
                recorder.observePollen(ms, fault != 4 || ms != 200, fault == 5 && ms == 200 ? 2700 : 2800,
                        fps * 2800 / 46, fps, 2);
            }
            recorder.savePollenSpeeds(s, 400, 46.0/2800);
            assert s.preDipFps == 44.5;
            if (fault != 0) {
                assert s.steadyFps == null && s.measuredFps == 44.5;
                continue;
            }
            assert s.steadyFps == 46 && s.measuredRpm == 2800;
            recorder.beginTrace(s, 400);
            assert s.trace[0][0] == -300;
            File file = File.createTempFile("pollen-velocity-", ".jsonl");
            file.deleteOnExit();
            new ShotLog(file).append(s);
            ShotLog log = new ShotLog(file);
            assert log.get(0).preDipFps == 44.5 && log.get(0).steadyFps == 46;
            assert log.fit(s.wheel).at(48).best.speed == 46;
        }
    }

    private static void oldGeometry() throws Exception {
        File file = File.createTempFile("old-pivot-", ".jsonl");
        file.deleteOnExit();
        Shot s = Shot.create();
        s.timeMs = 12345;
        s.wheel = Shot.Wheel.POLLEN;
        s.pollenForwardIn = s.pivotForwardIn = -4;
        s.nectarForwardIn = 4.0;
        s.alliance = "RED";
        s.cell = "Audience";
        s.xIn = 57.0;
        s.yIn = -13.25;
        s.headingDeg = 180.0;
        s.rangeIn = 41.0;
        s.requiredDeg = s.aimErrorDeg = 0.0;
        s.targetFps = s.measuredFps = 44.0;
        s.outcome = Shot.Outcome.SUCCESS;
        String original = new Gson().toJson(s);
        Files.writeString(file.toPath(),original);
        ShotLog log = new ShotLog(file);
        assert Files.readString(file.toPath()).equals(original);
        Shot revised = log.get(0);
        assert revised.originalRangeIn == 41 && revised.pivotForwardIn == 4 && revised.cellYIn == -12;
        assert Math.abs(revised.rangeIn - Math.hypot(33,1.25)) < 1e-8;
        assert revised.aimErrorDeg > 2 && revised.aimErrorDeg < 3 && revised.usable();
        log.label(0, Shot.Outcome.FAILURE, Shot.Note.UNKNOWN, true);
        Shot edited = new ShotLog(file).get(0);
        assert edited.originalRangeIn == 41 && edited.rangeIn.equals(revised.rangeIn);
        assert edited.outcome == Shot.Outcome.FAILURE && edited.commandedDeg == 0;
        assert Files.readString(file.toPath()).startsWith(original);
        s.rangeIn = 40.0;
        ShotGeometry.reinterpret(s);
        assert s.originalRangeIn == null && s.rangeIn == 40;
        System.out.println("Legacy geometry, nonmatching setup and correction/reload passed");
    }

    public static void main(String[] args) throws Exception {
        oldGeometry();
        pollenSpeedWindow();
        quadrants();
        runFilters();
        File file = File.createTempFile("shot-feed-", ".jsonl");
        file.deleteOnExit();
        ShotLog log = new ShotLog(file);
        ShotRecorder wheel = new ShotRecorder(Shot.Wheel.NECTAR);
        Shot a = Shot.create();
        a.wheel = Shot.Wheel.NECTAR;
        a.timeMs = System.currentTimeMillis();
        a.source = "DIP";
        a.rangeIn = 48.0;
        a.aimErrorDeg = 0.0;
        a.measuredFps = a.targetFps = 42;
        wheel.observe(799, 50, 2);
        wheel.observe(800, 41, 2);
        wheel.observe(980, 42, 2.1);
        wheel.observe(1000, 34, 4.5);
        wheel.beginTrace(a, 1000);
        log.append(a);
        assert a.trace.length == 3;
        ShotReview review = new ShotReview(log);
        var pad = new com.qualcomm.robotcore.hardware.Gamepad() {
            public boolean yWasPressed() { return y; }
            public boolean aWasPressed() { return a; }
            public boolean bWasPressed() { return b; }
            public boolean xWasPressed() { return x; }
        };
        pad.y = true;
        assert !review.edit(pad) && !log.get(0).upConfirmed && !log.get(0).reviewed;
        pad.y = false;
        pad.a = true;
        assert review.edit(pad) && log.get(0).usable() && log.get(0).outcome == Shot.Outcome.SUCCESS;
        pad.a = false;
        pad.b = true;
        assert review.edit(pad) && log.get(0).usable() && log.get(0).outcome == Shot.Outcome.FAILURE;
        pad.b = false;
        pad.x = true;
        assert review.edit(pad) && !log.get(0).usable() && !log.get(0).upConfirmed;
        a = log.get(0);
        assert log.review(a, Shot.Outcome.FAILURE, Shot.Note.HIGH, false, true);
        assert !log.review(a, Shot.Outcome.SUCCESS, Shot.Note.UNKNOWN, true, true);
        Shot edited = log.get(0);
        assert edited.usable() && edited.upConfirmed;
        wheel.observe(1100, 37, 3.8);
        wheel.observe(1300, 42, 2.2);
        Shot b = Shot.create();
        b.timeMs = a.timeMs+300;
        b.source = "MANUAL";
        b.wheel = a.wheel;
        wheel.beginTrace(b,1300);
        log.append(b);
        wheel.observe(1700,42,Double.NaN);
        wheel.observe(1701,43,2);
        wheel.finishTraces(log,true);
        assert log.get(0).trace.length == 6;
        assert log.get(0).trace[5][0] == 700;
        assert log.get(1).trace[0][0] == -200;
        assert log.get(0).note == Shot.Note.HIGH;
        assert log.review(edited, Shot.Outcome.UNKNOWN, Shot.Note.TIPPING, false, true);
        log.label(1,Shot.Outcome.UNKNOWN,Shot.Note.UNKNOWN,false);
        log = new ShotLog(file);
        assert log.size()==2 && log.get(1).reviewed && log.get(0).reviewed;
        assert !log.get(0).usable() && log.get(0).note==Shot.Note.TIPPING;
        // A historical scored label with no driver UP is recovered without touching the file.
        File legacy = File.createTempFile("shot-label-", ".jsonl");
        legacy.deleteOnExit();
        edited.upConfirmed = false;
        String original = new Gson().toJson(edited);
        Files.writeString(legacy.toPath(), original);
        ShotLog recovered = new ShotLog(legacy);
        assert recovered.get(0).upConfirmed && recovered.fit(a.wheel).at(48).eligible == 1;
        assert Files.readString(legacy.toPath()).equals(original);
        recovered.label(0, Shot.Outcome.UNKNOWN, Shot.Note.UNKNOWN, true);
        assert new ShotLog(legacy).fit(a.wheel).at(48).eligible == 0;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        assert log.get(0).usable() && log.get(0).trace[2][1]==34;
        assert log.get(0).currentTrace.length == 5 && log.get(0).currentTrace[2][1] == 4.5;
        assert log.get(1).currentTrace[0][0] == -200;
        Shot practice = Shot.create();
        practice.source = "SIMULATION";
        practice.timeMs = a.timeMs;
        practice.wheel = a.wheel;
        try { log.append(practice); throw new AssertionError(); } catch (IOException expected) {}
        ShotLog memory = new ShotLog();
        memory.append(practice);
        try { memory.append(a); throw new AssertionError(); } catch (IOException expected) {}
        Files.writeString(file.toPath(),"\n"+new Gson().toJson(practice), StandardOpenOption.APPEND);
        log = new ShotLog(file);
        assert log.size()==2 && log.unreadable()==1;
        System.out.println("Shot feed: trace overlap, edits, replay and isolation passed");
    }
}
