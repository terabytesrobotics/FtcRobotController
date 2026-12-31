package org.firstinspires.ftc.teamcode.training;

import java.io.File;
import java.nio.file.Files;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;

// Real detector, writer and replay. Scripted wheel samples, not a Hub or camera test.
public final class MatchRecordingCheck {
    public static void main(String[] args) throws Exception {
        File dir = Files.createTempDirectory("match-flight").toFile();
        MatchRecording run = new MatchRecording("RedTeleOp", dir);
        run.begin(1000);
        assert run.intakeDue(1000, 0, 0);
        assert !run.intakeDue(1200, 0, 0);
        assert run.intakeDue(1210, .65, .50);
        assert !run.intakeDue(1249, .65, .50);
        assert run.intakeDue(1250, .65, .50);
        assert run.intakeDue(1255, .65, 0);
        assert run.intakeDue(1260, 0, 0);
        assert run.intakeDue(1660, 0, 0);
        assert !run.intakeDue(1760, 0, 0);
        assert run.intakeDue(1910, 0, 0);
        assert Double.isNaN(MatchRecording.read(() -> { throw new IllegalStateException(); }));
        assert Double.isNaN(MatchRecording.read(() -> Double.POSITIVE_INFINITY));
        assert MatchRecording.read(() -> -42) == -42;
        run.flight.matchContext("RED", "NO POSE", null, 11.35, DriveSignal.ZERO, WheelPowers.ZERO, .65, 1000);
        run.flight.aim(42, 50, 20.0, null);
        org.firstinspires.ftc.teamcode.CellGate gate = new org.firstinspires.ftc.teamcode.CellGate(
                org.firstinspires.ftc.teamcode.Robot.Alliance.RED, true);
        gate.update(0, null);
        for (int i = 0; i <= 10; i++) {
            run.gates("SPIN", "Waiting for UP", i == 0 ? gate : null);
            long ms = 1000 + 40 * i;
            run.flight.intake(i < 8 ? .5 : 0, ms - 1000, 3.25, -500 + i, 1.1,
                    i < 8 ? 750 : 0, i < 8 ? 2.2 : Double.NaN);
            for (Shot.Wheel wheel : Shot.Wheel.values()) {
                boolean pollen = wheel == Shot.Wheel.POLLEN;
                ShotRecorder r = pollen ? run.pollen : run.nectar;
                boolean low = pollen ? i == 5 || i == 6 : i == 8;
                double rpm = low ? 2200 : 2500;
                boolean hit = r.detect(ms, 40, true, 2500, rpm, rpm * .016, low ? 4 : 2,
                        .65, i < 4 ? .7 : 0);
                assert hit == (pollen ? i == 6 : i == 8);
                if (hit) {
                    Shot s = Shot.create();
                    s.wheel = wheel;
                    s.timeMs = System.currentTimeMillis();
                    s.sampleMs = ms;
                    s.targetFps = 40;
                    s.measuredFps = 40.0;
                    r.beginTrace(s, ms);
                    run.record(s, null);
                }
            }
        }
        for (int i=0; i<200 && !run.status().startsWith("2/2"); i++) Thread.sleep(10);
        assert run.status().equals("2/2 saved") : run.status();
        File journal = dir.listFiles((d, name) -> name.endsWith(".jsonl"))[0];
        assert new ShotLog(journal).size() == 2; // already readable before STOP or recovery
        run.close();
        run.close();
        ShotLog read = new ShotLog(journal);
        assert read.size() == 2 && read.unreadable() == 0;
        assert Files.readAllLines(journal.toPath()).size() == 4;
        File csv = new File(dir, journal.getName().replace(".jsonl", ".csv"));
        for (int i=0; i<200 && (!csv.exists() || Files.readAllLines(csv.toPath()).size()<23); i++) Thread.sleep(10);
        List<String> lines = Files.readAllLines(csv.toPath());
        assert lines.size() == 23;
        List<String> header = java.util.Arrays.asList(lines.get(0).split(","));
        for (int i=1; i<lines.size(); i++) {
            int frame = (i-1)/2;
            String[] row = lines.get(i).split(",");
            assert row.length == header.size();
            assert row[header.indexOf("feedGate")].equals("\"Waiting for UP\"");
            assert row[header.indexOf("cellGate")].equals(frame == 0 ? "\"No camera result\"" : "n/a");
            assert Long.parseLong(row[header.indexOf("intakeVideoMs")]) == 40 * frame;
            assert row[header.indexOf("intakeReadMs")].equals("3.25");
            assert row[header.indexOf("collectorDuty")].equals("0.65");
            assert Double.parseDouble(row[header.indexOf("collectorTicksPerSec")]) == -500 + frame;
            assert row[header.indexOf("collectorAmps")].equals("1.1");
            assert row[header.indexOf("nectarKickerDuty")].equals(frame < 8 ? "0.5" : "0.0");
            assert row[header.indexOf("nectarKickerTicksPerSec")].equals(frame < 8 ? "750.0" : "0.0");
            assert row[header.indexOf("nectarKickerAmps")].equals(frame < 8 ? "2.2" : "NaN");
        }
        System.out.println("Intake cadence, duty transitions, paired samples and channel faults passed");
        for (int i=0; i<2; i++) {
            Shot shot = read.get(i);
            assert shot.eventNumber == i+1 && shot.opMode.equals("RedTeleOp");
            assert !shot.reviewed && !shot.usable() && shot.outcome == Shot.Outcome.UNKNOWN;
            assert shot.trace[shot.trace.length-1][0] == 400 - shot.videoMs;
            assert shot.currentTrace.length == shot.trace.length;
            assert shot.videoMs == (i == 0 ? 240 : 320);
            String[] row = lines.get(1 + i + (int)(shot.videoMs/40)*2).split(",");
            assert row.length == header.size();
            assert row[header.indexOf("hit")].equals("true");
            assert row[header.indexOf("sampleMs")].equals(shot.sampleMs.toString());
            assert row[header.indexOf("videoMs")].equals(shot.videoMs.toString());
            assert row[header.indexOf("runId")].equals(shot.runId);
            assert row[header.indexOf("rangeIn")].equals("NaN");
            assert row[header.indexOf("volts")].equals("11.35");
        }
        MatchRecording next = new MatchRecording("BlueAuto", dir);
        next.close();
        assert dir.listFiles((d, name) -> name.endsWith(".jsonl")).length == 2;
        assert new ShotLog(journal).size() == 2;
        try {
            ShotLog.forRecording(journal);
            throw new AssertionError("must not reuse a populated journal");
        } catch (java.io.IOException expected) { /* separate run only */ }
        MatchRecording failed = new MatchRecording("RedAuto", journal);
        assert failed.status().contains("Journal unavailable");
        failed.close();
        assert new ShotLog(journal).size() == 2;
        System.out.println("Both detectors, no labels, paired CSV clocks, partial STOP traces and separate runs passed");
    }
}
