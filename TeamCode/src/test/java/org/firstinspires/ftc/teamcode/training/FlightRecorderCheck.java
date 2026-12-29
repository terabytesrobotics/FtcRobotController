package org.firstinspires.ftc.teamcode.training;

import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import java.io.File;
import java.nio.file.Files;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

public final class FlightRecorderCheck {
    static void offer(FlightRecorder f, long t, String phase, String reason, int i) {
        FlightRecorder.Row r = f.reserve(t, phase, reason, "READY");
        assert r != null;
        r.alliance = "RED"; r.wheel = "POLLEN";
        r.loopMs = 12; r.x = 63; r.y = -36; r.heading = -180;
        r.hasPose = true; r.podX = i; r.podY = -i;
        r.tx = 46; r.ty = -36; r.th = 180;
        r.drive = new DriveSignal(.2,0,0);
        r.powers = new WheelPowers(.2,.2,.2,.2);
        f.publish(r);
    }

    static List<String> read(File dir, int count) throws Exception {
        for (int i=0;i<200;i++) {
            File[] files = dir.listFiles();
            if (files != null && files.length==1) {
                List<String> lines = Files.readAllLines(files[0].toPath());
                if (lines.size() == count) return lines;
            }
            Thread.sleep(10);
        }
        throw new AssertionError("CSV not flushed");
    }

    private static void detectorLog() throws Exception {
        File directory = Files.createTempDirectory("detector-flight").toFile();
        FlightRecorder log = FlightRecorder.detectorLog(directory);
        ShotDetector pollen = new ShotDetector(Shot.Wheel.POLLEN), nectar = new ShotDetector(Shot.Wheel.NECTAR);
        // At 25 Hz, first load misses the current threshold. Second has delayed current.
        for (int i = 0; i <= 14; i++) {
            long ms = 1000 + i * 40;
            double rpm = i == 4 || i == 12 || i == 13 ? 2450 : 2800;
            double amps = i == 4 ? 2.8 : i == 13 ? 3.5 : 2;
            boolean hit = nectar.sample(ms, true, 2800, rpm, amps);
            assert hit == (i == 13);
            log.detectorSample(ms, 40, Shot.Wheel.NECTAR, true, 2800, rpm, amps, .6, .7, nectar, hit);
            assert !pollen.sample(ms, false, 1100, 0, Double.NaN);
            log.detectorSample(ms, 40, Shot.Wheel.POLLEN, false, 1100, 0, Double.NaN, 0, .3, pollen, false);
        }
        List<String> lines = read(directory, 31);
        log.close();
        assert directory.list()[0].startsWith("detector-");
        assert lines.get(9).contains("WAIT_CURRENT,false");
        assert lines.get(13).contains("WINDOW_EXPIRED,false");
        assert lines.get(27).contains("true,true,HIT,true");
        ShotDetector[] replay = {new ShotDetector(Shot.Wheel.POLLEN), new ShotDetector(Shot.Wheel.NECTAR)};
        for (int i = 1; i < lines.size(); i++) {
            String[] row = lines.get(i).split(",");
            assert row.length == 22 && row.length == lines.get(0).split(",").length;
            ShotDetector d = replay[Shot.Wheel.valueOf(row[4]).ordinal()];
            boolean hit = d.sample(Long.parseLong(row[2]), Boolean.parseBoolean(row[5]),
                    Double.parseDouble(row[6]), Double.parseDouble(row[7]), Double.parseDouble(row[8]));
            assert hit == Boolean.parseBoolean(row[20]) && d.decision.equals(row[19]);
            assert row[21].equals("0");
        }
        System.out.println("Detector CSV: both channels, missed load, delayed hit, exact replay passed");
    }

    public static void main(String[] args) throws Exception {
        detectorLog();
        File dir = Files.createTempDirectory("auto-flight").toFile();
        FlightRecorder f = new FlightRecorder(dir);
        long start = System.nanoTime();
        offer(f,start,"INIT","",1);
        assert f.reserve(start+49_999_999,"INIT","","READY")==null;
        offer(f,start+50_000_000,"INIT","",2);
        List<String> lines = read(dir,3); // readable before close
        String[] row = lines.get(2).split(",");
        assert row.length == lines.get(0).split(",").length && row.length == 31;
        assert row[11].equals("2") && row[12].equals("-2") && row[16].equals("-17.0");
        assert Double.parseDouble(row[18])==0 && row[22].equals("0.2");
        offer(f,start+51_000_000,"ABORTED","lost, \"pose\"\nstop",3);
        f.close();
        assert read(dir,4).get(3).contains("\"lost, \"\"pose\"\" stop\"");
        assert f.reserve(start+100_000_000,"STOP","","READY")==null;

        File slow = Files.createTempDirectory("slow-flight").toFile();
        CountDownLatch blocked = new CountDownLatch(1), release = new CountDownLatch(1);
        FlightRecorder stalled = new FlightRecorder(new File(slow.getPath()) {
            @Override public boolean isDirectory() {
                blocked.countDown();
                try { release.await(5,TimeUnit.SECONDS); } catch (InterruptedException e) { throw new AssertionError(); }
                return true;
            }
        });
        assert blocked.await(2,TimeUnit.SECONDS);
        long t = System.nanoTime();
        for (int i=0;i<128;i++) offer(stalled,t+i*50_000_000L,"DRIVE","",i);
        long before = System.nanoTime();
        for (int i=128;i<100128;i++) assert stalled.reserve(t+i*50_000_000L,"DRIVE","","READY")==null;
        long cost = System.nanoTime()-before;
        assert stalled.status().contains("dropped 100000");
        release.countDown();
        stalled.close();
        lines = read(slow,129);
        for (int i=0;i<128;i++) assert Integer.parseInt(lines.get(i+1).split(",")[11])==i;
        System.out.println("Blocked writer: 100000 dropped offers in "+cost/1e6+" ms; 128 queued rows intact");
        FlightRecorder bad = new FlightRecorder(Files.createTempFile("not-a-directory",".tmp").toFile());
        for (int n=0;n<100 && !bad.status().startsWith("CSV unavailable");n++) Thread.sleep(10);
        assert bad.status().startsWith("CSV unavailable");
        assert bad.reserve(t,"INIT","","READY")==null;
        System.out.println("FlightRecorderCheck passed: periodic flush, CSV, cadence, change, stop and error");
    }
}
