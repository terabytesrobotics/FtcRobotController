package org.firstinspires.ftc.teamcode.training;

import com.google.gson.JsonObject;
import com.google.gson.Gson;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.WallStart;
import java.io.File;
import java.nio.file.Files;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Scanner;

import static org.firstinspires.ftc.teamcode.training.ShotRun.Phase.*;

// Run with java -ea, not on the Hub. Real journal, adviser and controller; scripted sensors.
public final class ShotRunCheck {
    private static final ShotAdvisor.Target TARGET = new ShotAdvisor.Target(
            Shot.Wheel.POLLEN, "RED", "Audience", 20, -12, 4, 0, 46.75);
    private final File file = File.createTempFile("shot-run-", ".jsonl");
    private final ShotLog log = new ShotLog(file);
    private final ShotRun run;
    private long now;
    private double x = 45, y = -20, h, fps;
    private boolean held, confirm, cancel, driver = true, paired = true;

    private ShotRunCheck() throws Exception { this(TARGET); }
    private ShotRunCheck(ShotAdvisor.Target target) throws Exception { this(target, null, 100); }
    private ShotRunCheck(ShotAdvisor.Target target, WallStart wall, int pulseMs) throws Exception {
        file.deleteOnExit();
        run = new ShotRun(log, target, pulseMs, wall);
    }

    private void tick() {
        run.tick(now += 50, x, y, h, fps, driver, paired, held, confirm, cancel);
        if (run.phase() != DRIVE && run.phase() != DEPART) {
            assert run.drive().getForward() == 0 && run.drive().getLeft() == 0
                    && run.drive().getCounterclockwise() == 0;
        }
    }

    private void start() {
        held = confirm = false;
        tick();
        assert run.phase() == READY : run.status();
        held = confirm = true;
        tick();
        assert run.phase() == DRIVE;
        confirm = false;
    }

    private void spin() {
        start();
        ShotAdvisor.Advice p = run.plan();
        x = p.xIn; y = p.yIn; h = p.headingDeg + 360;
        for (int i=0; i<7; i++) { tick(); assert run.phase() == DRIVE; }
        tick();
        assert run.phase() == SPIN;
    }

    private void feed() {
        spin();
        fps = run.plan().speedFps;
        for (int i=0; i<6; i++) tick();
        fps *= .90;
        tick();
        fps = run.plan().speedFps;
        for (int i=0; i<7; i++) { tick(); assert run.phase() == SPIN; }
        tick();
        assert run.phase() == FEED;
    }

    private Shot capture() throws Exception {
        feed();
        Shot s = Shot.create();
        s.source = "RPM_CURRENT";
        s.wheel = TARGET.wheel;
        s.timeMs = 1234;
        s.xIn = x; s.yIn = y; s.headingDeg = h;
        s.pivotForwardIn = TARGET.forward;
        s.alliance = TARGET.alliance; s.cell = TARGET.cell;
        s.measuredFps = fps - .1;
        s.targetFps = fps;
        s.aimErrorDeg = 0.;
        s.rangeIn = (double)run.plan().rangeIn;
        s.upConfirmed = true;
        s.modelFps = 15.; s.theoryFps = 20.;
        log.append(s);
        run.recorded(s);
        assert run.phase() == REVIEW && !run.active();
        return s;
    }

    private void aborted() {
        tick();
        assert run.phase() == ABORTED : run.status();
        driver = paired = held = confirm = true;
        cancel = false; x = 45;
        tick();
        assert run.phase() == ABORTED && !run.active();
    }

    private static void failures() throws Exception {
        for (int i=0; i<13; i++) {
            ShotRunCheck f = new ShotRunCheck();
            if (i < 4) f.feed();
            else if (i < 8) f.spin();
            else f.start();
            switch (i) {
                case 0: f.paired = false; break;
                case 1: f.held = false; break;
                case 2: f.x = Double.NaN; break;
                case 3: f.driver = false; break;
                case 4: f.h += 5; break;
                case 5: f.fps = Double.NaN; break;
                case 6: f.fps = 80; break;
                case 7: for (int n=0;n<100;n++) f.tick(); break;
                case 8: f.x = 39; break;
                case 9: f.cancel = true; break;
                case 10: f.now += 151; break;
                case 11: for (int n=0;n<200;n++) f.tick(); break;
                case 12: f.log.append(Shot.create()); break;
            }
            f.aborted();
        }
        ShotRunCheck f = new ShotRunCheck();
        f.feed();
        f.run.recorded(Shot.create());
        f.aborted();
        f = new ShotRunCheck();
        f.feed();
        Shot missing = Shot.create();
        missing.wheel = TARGET.wheel;
        f.run.recorded(missing);
        f.aborted();
        f = new ShotRunCheck();
        f.feed();
        f.tick();
        assert f.run.phase() == FEED;
        f.tick();
        assert f.run.phase() == ABORTED && !f.run.spinning() && f.log.size() == 0;
        f.aborted();
        f = new ShotRunCheck();
        f.capture();
        f.log.label(0, Shot.Outcome.UNKNOWN, Shot.Note.JAM, true);
        f.aborted();
        f = new ShotRunCheck();
        assert new ShotRun(new ShotLog(), TARGET, 100).phase() == ABORTED;
        assert new ShotRun(f.log, TARGET, 0).phase() == ABORTED;
        assert new ShotRun(f.log, TARGET, 251).phase() == ABORTED;
        Files.write(f.file.toPath(), "bad row".getBytes());
        assert new ShotRun(new ShotLog(f.file), TARGET, 100).phase() == ABORTED;
    }

    private void review() throws Exception {
        held = confirm = true;
        tick();
        assert !run.active();
        paired = false; tick();
        assert run.phase() == HOLD;
        paired = true;
        tick();
        assert !run.active();
        Shot s = capture();
        assert log.fit(s.wheel).at(s.rangeIn).eligible == 0;
        ShotRun restarted = new ShotRun(new ShotLog(file), TARGET, 100);
        restarted.tick(now, x,y,h, fps, true,true, false,false,false);
        assert restarted.phase() == REVIEW;
        confirm = true;
        for (int n=0; n<400; n++) { tick(); assert run.phase() == REVIEW && run.plan() == null; }
        Shot other = Shot.create();
        other.wheel = Shot.Wheel.NECTAR; other.timeMs = 5678; other.source = "DIP";
        log.append(other);
        log.label(1, Shot.Outcome.SUCCESS, Shot.Note.UNKNOWN, true);
        tick();
        assert run.phase() == REVIEW;
        log.label(0, Shot.Outcome.SUCCESS, Shot.Note.SETTLED, true);
        tick();
        assert run.phase() == READY && run.plan().trials == 1 && run.plan().makes == 1;
        assert log.fit(s.wheel).at(s.rangeIn).best.speed == s.measuredFps;
        assert run.plan().speedFps == s.targetFps;
        log.label(0, Shot.Outcome.FAILURE, Shot.Note.HIGH, true);
        tick();
        assert run.plan().trials == 0 && run.phase() == READY;
        assert log.fit(s.wheel).at(s.rangeIn).failures == 1;
        assert log.review(log.get(0), Shot.Outcome.UNKNOWN, Shot.Note.UNKNOWN, true, false);
        tick();
        assert run.phase() == REVIEW;
        log.label(0, Shot.Outcome.UNKNOWN, Shot.Note.TIPPING, false);
        tick();
        assert run.phase() == READY && run.plan().trials == 0;
        assert log.fit(s.wheel).at(s.rangeIn).eligible == 0;
        log.label(0, Shot.Outcome.SUCCESS, Shot.Note.SETTLED, true);
        tick();
        assert run.plan().trials == 1 && !run.active();
        start();
        log.label(0, Shot.Outcome.FAILURE, Shot.Note.LONG, true);
        aborted();
    }
    private static JsonObject request(SpotterServer server, String path, String session,
                                      int expected) throws Exception {
        HttpURLConnection c = (HttpURLConnection)new URL("http://127.0.0.1:" + server.getListeningPort() + path)
                .openConnection();
        c.setReadTimeout(3000);
        c.setRequestProperty("X-Spotter-Session", session);
        if (path.startsWith("/label")) c.setRequestMethod("POST");
        try {
            assert c.getResponseCode() == expected : c.getResponseCode();
            if (expected != 200) return null;
            try (Scanner scanner = new Scanner(c.getInputStream(), "UTF-8")) {
                return new Gson().fromJson(scanner.useDelimiter("\\A").next(), JsonObject.class);
            }
        } finally { c.disconnect(); }
    }

    private void http() throws Exception {
        SpotterServer server = new SpotterServer("127.0.0.1", 0, name -> "", log, false);
        server.start(3000, true);
        try {
            server.started();
            JsonObject data = request(server, "/feed", "", 200);
            String session = data.get("session").getAsString();
            String poll = "/feed?since=" + data.get("version").getAsString();
            request(server, poll, "wrong", 204);
            assert !server.spotterPresent();
            request(server, poll, session, 204);
            paired = server.spotterPresent();
            Shot s = capture();
            String label = "/label?id=" + s.id + "&edited=0&outcome=SUCCESS&note=SETTLED&up=true&done=true";
            request(server, label, "", 403);
            request(server, label, "wrong", 403);
            tick();
            assert run.phase() == REVIEW;
            request(server, label, session, 200);
            request(server, label, session, 409);
            tick();
            assert run.phase() == READY && run.plan().makes == 1;
            assert new ShotLog(file).get(0).reviewed;
            start();
            Thread.sleep(1600);
            paired = server.spotterPresent();
            assert !paired;
            aborted();
        } finally { server.stop(); }
    }

    private static ShotRunCheck atWall(boolean red, boolean stageOnly) throws Exception {
        WallStart wall = new WallStart(red ? Robot.Alliance.RED : Robot.Alliance.BLUE);
        int sign = red ? 1 : -1;
        ShotAdvisor.Target target = new ShotAdvisor.Target(Shot.Wheel.POLLEN, red ? "RED" : "BLUE",
                red ? "Audience" : "Non-audience", sign * 20, -sign * 12, 4, 0, stageOnly ? 0 : 42);
        ShotRunCheck f = new ShotRunCheck(target, wall, stageOnly ? 0 : 100);
        f.x = sign * 62;
        f.y = -sign * 36;
        f.h = red ? -180 : 0;
        assert wall.matches(f.x,f.y,f.h) && wall.stageXIn == sign * 46;
        assert Math.abs(wall.xIn) + WallStart.REAR == 72 && WallStart.FRONT == 8;
        assert Math.abs(wall.xIn - wall.stageXIn) == 16;
        assert 72 - Math.abs(wall.yIn) - WallStart.LEFT == 28 && WallStart.RIGHT == 8;
        return f;
    }

    private void depart() {
        tick();
        assert run.phase() == WALL_READY && run.plan() == null;
        held = confirm = true;
        tick();
        assert run.phase() == DEPART;
        assert run.drive().getForward() > 0 && run.drive().getForward() <= .20;
        assert run.drive().getLeft() == 0 && run.drive().getCounterclockwise() == 0;
    }

    private static void wallStarts() throws Exception {
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            WallStart wall = new WallStart(alliance);
            int[] writes = {0};
            java.util.function.Predicate<org.firstinspires.ftc.robotcore.external.navigation.Pose2D> write = pose -> {
                writes[0]++;
                return true;
            };
            assert !wall.seedOnce(false, write) && !wall.seeded() && writes[0] == 0;
            assert wall.seedOnce(true, write) && wall.seeded();
            assert !wall.matches(wall.stageXIn, wall.yIn, wall.headingDeg);
            for (boolean ready : new boolean[]{true, true, false, true})
                assert !wall.seedOnce(ready, write);
            assert writes[0] == 1;
            WallStart failed = new WallStart(alliance);
            assert failed.seedOnce(true, pose -> false) && failed.writeFailed() && !failed.seeded();
            assert !failed.seedOnce(true, write) && writes[0] == 1;
            assert new WallStart(alliance).seedOnce(true, write) && writes[0] == 2;
        }
        System.out.println("Wall seed passed: delayed readiness, once only, recovery, failed write and re-init");
        for (boolean red : new boolean[]{true,false}) for (boolean stageOnly : new boolean[]{true,false}) {
            ShotRunCheck f = atWall(red, stageOnly);
            f.depart();
            for (int i=0; i<17; i++) {
                f.x += red ? -1 : 1;
                f.tick();
                assert f.run.phase() == DEPART && !f.run.spinning();
                assert f.run.drive().getLeft() == 0 && f.run.drive().getCounterclockwise() == 0;
            }
            assert f.run.drive().getForward() == 0;
            for (int n=0;n<15;n++) f.tick();
            assert f.run.phase() == (stageOnly ? STAGED : READY);
            f.confirm = false; f.tick();
            f.confirm = true; f.tick();
            assert !f.run.active() && f.log.size() == 0;
            if (stageOnly) {
                f.held = f.confirm = false; f.tick();
                f.held = f.confirm = true; f.tick();
                assert f.run.phase() == STAGED && f.run.plan() == null;
            } else {
                f.start();
                assert f.run.drive().getCounterclockwise() < 0;
                f.x = red ? 52 : -52;
                f.aborted();
            }
        }
        ShotRunCheck f = atWall(true, false);
        f.h = 0; f.tick();
        assert f.run.phase() == HOLD;
        f.h = 180;
        Shot pending = Shot.create();
        pending.wheel = TARGET.wheel; pending.timeMs = 1; pending.source = "DIP";
        f.log.append(pending); f.tick();
        assert f.run.phase() == REVIEW;
        f.log.label(0, Shot.Outcome.UNKNOWN, Shot.Note.UNKNOWN, false);
        f.depart();
        f.paired = false; f.aborted();
        f = atWall(true, true); f.depart(); f.held = false; f.aborted();
        f = atWall(true, true); f.depart(); f.y += 2; f.aborted();
        f = atWall(true, true); f.depart(); f.h += 4; f.aborted();
        f = atWall(true, true); f.depart(); f.x = Double.NaN; f.aborted();
        f = atWall(true, true); f.depart(); f.x = 65; f.aborted();
        f = atWall(true, true); f.depart(); f.now += 200; f.aborted();
        System.out.println("Wall starts passed: both alliances, staging only, re-arm, corridor and interlocks");
    }

    public static void main(String[] args) throws Exception {
        wallStarts();
        failures();
        new ShotRunCheck().review();
        for (int side : new int[]{1,-1}) for (int wall : new int[]{1,-1})
            for (Shot.Wheel wheel : Shot.Wheel.values()) {
                ShotRunCheck f = new ShotRunCheck(new ShotAdvisor.Target(wheel, wall>0?"BLUE":"RED",
                        side>0?"Audience":"Non-audience", 20*side, 12*wall,
                        wheel == Shot.Wheel.POLLEN ? 4 : -4, 0, 42));
                f.x = 45*side; f.y = 14*wall; f.h = 90;
                f.start();
                ShotAdvisor.Advice p = f.run.plan();
                assert p.wheel == wheel && p.speedFps <= 42;
                assert p.xIn*side >= 41 && p.yIn*wall > 0;
                assert Math.signum(f.run.drive().getForward()) == Math.signum(p.yIn-f.y);
                assert Math.signum(f.run.drive().getLeft()) == Math.signum(f.x-p.xIn);
                assert Math.hypot(f.run.drive().getForward(),f.run.drive().getLeft()) <= .200001;
            }
        new ShotRunCheck().http();
        System.out.println("ShotRunCheck passed: motion, feed, review, refit, abort, PIN-free HTTP and session checks");
    }
}
