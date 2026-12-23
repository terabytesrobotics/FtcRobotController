package org.firstinspires.ftc.teamcode.training;

import com.google.gson.Gson;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.StandardOpenOption;

// Host fixtures only. Exercise the recorder's time window without constructing any SDK hardware.
public final class ShotFeedCheck {
    private static void quadrants() throws Exception {
        File file = File.createTempFile("quadrant-check-", ".jsonl");
        file.deleteOnExit();
        ShotLog log = new ShotLog(file);
        var pollen = Shot.Wheel.POLLEN;
        var local = new ShotAdvisor.Target(pollen, "RED", "Audience",20,-13.25,-4,0,46.75);
        var targets = java.util.List.of(local);
        var seed = ShotAdvisor.choose(log.snapshot(),targets);
        assert seed.xIn>0 && seed.yIn<0 && seed.rangeIn==42;
        for (int i=0;i<10;i++) {
            int sx=(i&1)==0?-1:1, sy=(i&2)==0?1:-1;
            Shot s=Shot.create();
            s.source="JOURNAL_TEST_FIXTURE";
            s.timeMs=1000+i;
            s.wheel=pollen;
            s.cell=sx==1?"Audience":"Non-audience";
            s.alliance=sy==1?"BLUE":"RED";
            s.rangeIn=42.0;
            s.measuredFps=s.targetFps=i<5?46:44;
            s.aimErrorDeg=0.0;
            // Nonzero lateral offset: build each physical chassis from the same reflected pivot.
            double angle=Math.toRadians(45);
            double ux=sx*Math.cos(angle), uy=sy*Math.sin(angle);
            s.headingDeg=Math.toDegrees(Math.atan2(-uy,-ux));
            s.pivotForwardIn=-4;
            s.pivotLeftIn=2;
            s.xIn=sx*20+38*ux-2*uy;
            s.yIn=sy*13.25+38*uy+2*ux;
            double[] pivot=ShotAdvisor.canonicalPivot(s);
            assert Math.abs(pivot[0]-(20+42*Math.cos(angle)))<1e-8;
            assert Math.abs(pivot[1]-(13.25+42*Math.sin(angle)))<1e-8;
            log.append(s);
            if (i==0) {
                // Pending in BLUE non-audience reserves the RED audience equivalent, even at other speeds.
                var next=ShotAdvisor.choose(log.snapshot(),targets);
                assert next.rangeIn!=42;
                assert next.xIn>0 && next.yIn<0;
                assert log.fit(pollen).at(42).eligible==0;
                log.label(0,Shot.Outcome.UNKNOWN,Shot.Note.UNKNOWN,false);
                assert ShotAdvisor.choose(log.snapshot(),targets).rangeIn==42;
            }
            log.label(i,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
            if (i==0) {
                var seen=ShotAdvisor.choose(log.snapshot(),targets);
                assert seen.nearby==1 && seen.makes==1;
            }
        }
        assert log.fit(pollen).predict(42)==44;
        assert log.fit(pollen).at(42).eligible==10;
        assert log.fit(Shot.Wheel.NECTAR).rows.isEmpty();
        log.label(0,Shot.Outcome.FAILURE,Shot.Note.HIGH,true);
        assert Double.isNaN(log.fit(pollen).predict(42));
        var reopened=ShotAdvisor.choose(log.snapshot(),targets);
        assert reopened.rangeIn==42 && reopened.speedFps==46 && reopened.makes==4;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.WRONG_CELL,true);
        assert log.fit(pollen).at(42).eligible==9;
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        log=new ShotLog(file);
        assert log.size()==10 && log.fit(pollen).predict(42)==44;
        Shot cross=Shot.create();
        cross.cell="Non-audience"; cross.alliance="BLUE";
        cross.headingDeg=0.0; cross.xIn=-45.0; cross.yIn=-10.0;
        assert ShotAdvisor.canonicalPivot(cross)[1]==-10; // Not abs(y).
        cross.cell=null;
        assert ShotAdvisor.canonicalPivot(cross)==null;
        System.out.println("Quadrants: four physical transforms, pivot, pending, pooling, corrections and replay passed");
    }

    public static void main(String[] args) throws Exception {
        quadrants();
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
        wheel.observe(799, 50);
        wheel.observe(800, 41);
        wheel.observe(980, 42);
        wheel.observe(1000, 34);
        wheel.beginTrace(a, 1000);
        log.append(a);
        assert a.trace.length == 3;
        assert log.review(a, Shot.Outcome.FAILURE, Shot.Note.HIGH, true, true);
        assert !log.review(a, Shot.Outcome.SUCCESS, Shot.Note.UNKNOWN, true, true);
        Shot edited = log.get(0);
        assert edited.usable();
        wheel.observe(1100, 37);
        wheel.observe(1300, 42);
        Shot b = Shot.create();
        b.timeMs = a.timeMs+300;
        b.source = "MANUAL";
        b.wheel = a.wheel;
        wheel.beginTrace(b,1300);
        log.append(b);
        wheel.observe(1700,42);
        wheel.observe(1701,43);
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
        log.label(0,Shot.Outcome.SUCCESS,Shot.Note.SETTLED,true);
        assert log.get(0).usable() && log.get(0).trace[2][1]==34;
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
