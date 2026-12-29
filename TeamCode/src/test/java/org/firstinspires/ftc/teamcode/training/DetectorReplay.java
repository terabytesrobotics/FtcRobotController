package org.firstinspires.ftc.teamcode.training;

import java.io.BufferedReader;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;

// Host only. Optional expected events: POLLEN:elapsedMs NECTAR:elapsedMs ... in time order.
public final class DetectorReplay {
    private static void belowTarget() {
        for (int mode=0; mode<8; mode++) {
            ShotDetector d = new ShotDetector(Shot.Wheel.POLLEN, mode != 1);
            for (int ms=0; ms<600; ms+=40)
                assert !d.sample(ms,true,2800,2500,ms==40 ? 5 : 3);
            assert !d.sample(600,true,2800,2300,mode==2 ? 3 : 3.3);
            boolean hit=d.sample(mode==3 ? 760 : 640,mode!=4,mode==5 ? 2700 : 2800,
                    mode==6 ? 2500 : 2300,mode==2 ? 3 : mode==7 ? Double.NaN : 3.3);
            assert hit == (mode==0);
            if (!hit) continue;
            assert d.decision.equals("HIT_OFF_SPEED") && d.preDipRpm()==2500 && d.preDipMs()==560;
            for (int ms=680; ms<1200; ms+=40) assert !d.sample(ms,true,2800,2300,3.5);
        }
        ShotDetector slow = new ShotDetector(Shot.Wheel.POLLEN, true);
        for (int ms=0;ms<5000;ms+=40)
            assert !slow.sample(ms,true,2800,2680-.1*ms,3+ms*.0001);
    }

    public static void main(String[] args) throws Exception {
        belowTarget();
        ShotDetector pollen = new ShotDetector(Shot.Wheel.POLLEN, true);
        ShotRecorder recorder = new ShotRecorder(Shot.Wheel.POLLEN);
        double fpsPerRpm = Math.PI * 96 / 304.8 / 60;
        int averaged = 0;
        ShotDetector nectar = new ShotDetector(Shot.Wheel.NECTAR);
        List<String> recorded = new ArrayList<>(), replayed = new ArrayList<>();
        int samples = 0, withCurrentRise = 0;
        try (BufferedReader csv = Files.newBufferedReader(Paths.get(args[0]))) {
            String header = csv.readLine();
            if (header == null || !header.startsWith("unixMs,elapsedMs,sampleMs,loopMs,wheel,enabled,targetRpm,rpm,amps,")
                    || !header.endsWith(",decision,hit,dropped"))
                throw new IllegalArgumentException("Expected a detector CSV");
            for (String line; (line = csv.readLine()) != null; ) {
                String[] row = line.split(",", -1);
                if (row.length != 22 || !row[21].equals("0"))
                    throw new IllegalArgumentException("Incomplete recording at sample " + samples);
                ShotDetector detector;
                switch (row[4]) {
                    case "POLLEN": detector = pollen; break;
                    case "NECTAR": detector = nectar; break;
                    default: throw new IllegalArgumentException(row[4]);
                }
                samples++;
                String event = row[4] + ":" + row[1];
                if (Boolean.parseBoolean(row[20])) recorded.add(event);
                long ms = Long.parseLong(row[2]);
                boolean enabled = Boolean.parseBoolean(row[5]);
                double target = Double.parseDouble(row[6]), rpm = Double.parseDouble(row[7]);
                double amps = Double.parseDouble(row[8]);
                if (detector == pollen) recorder.observePollen(ms, enabled, target, rpm, rpm * fpsPerRpm, amps);
                if (detector.sample(ms, enabled, target, rpm, amps)) {
                    replayed.add(event);
                    if (detector.riseSeen) withCurrentRise++;
                    if (detector == pollen) {
                        Shot shot = Shot.create();
                        if ("HIT_OFF_SPEED".equals(pollen.decision)) shot.source = "RPM_DIP_OFF_SPEED";
                        shot.targetFps = target * fpsPerRpm;
                        shot.measuredRpm = pollen.preDipRpm();
                        shot.measuredFps = shot.measuredRpm * fpsPerRpm;
                        recorder.savePollenSpeeds(shot, ms, fpsPerRpm);
                        if (shot.steadyFps != null) averaged++;
                    }
                }
            }
        }
        System.out.println(samples + " samples; recorded " + recorded + "; replay " + replayed
                + "; coincident current rises: " + withCurrentRise + "; pollen early averages: " + averaged);
        if (samples == 0 || args.length > 1 && replayed.size() != args.length - 1)
            throw new AssertionError("Unexpected sample or hit count");
        for (int i = 1; i < args.length; i++) {
            String[] expected = args[i].split(":"), actual = replayed.get(i - 1).split(":");
            if (!expected[0].equals(actual[0]) || Math.abs(Long.parseLong(expected[1]) - Long.parseLong(actual[1])) > 100)
                throw new AssertionError("Expected " + args[i] + " within 100 ms");
        }
    }
}
