package org.firstinspires.ftc.teamcode.training;

import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.CellGate;
import org.firstinspires.ftc.teamcode.ShotTheory;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;

import java.io.File;
import java.io.IOException;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.RejectedExecutionException;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.function.DoubleSupplier;

// Passive capture only. No controls, model selection, HTTP server or review gate on the drive loop.
public final class MatchRecording {
    final ShotRecorder pollen = new ShotRecorder(Shot.Wheel.POLLEN, true);
    final ShotRecorder nectar = new ShotRecorder(Shot.Wheel.NECTAR);
    private final String mode;
    private final ThreadPoolExecutor writer = new ThreadPoolExecutor(1, 1, 0, TimeUnit.MILLISECONDS,
            new ArrayBlockingQueue<>(64), task -> {
                Thread thread = new Thread(task, "ShotJournal");
                thread.setPriority(Thread.MIN_PRIORITY);
                return thread;
            });
    private ShotLog journal;
    final FlightRecorder flight;
    private int detected;
    private volatile int saved;
    private volatile String fault;
    private boolean closed;
    private long startMs = -1;
    private long intakeMs = -1, fastUntilMs;
    private double lastCollectorDuty, lastNectarDuty, readMs;
    private double collectorTicks, collectorAmps, nectarTicks, nectarAmps;
    private String lastEvent = "No dips yet";

    public MatchRecording(String mode) {
        this(mode, new File(AppUtil.FIRST_FOLDER, "shot-flights"));
    }

    MatchRecording(String mode, File directory) {
        this.mode = mode;
        String baseName = null;
        try {
            if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory())
                throw new IOException("Cannot create log directory");
            File file = File.createTempFile(mode + "-" + System.currentTimeMillis() + "-", ".jsonl", directory);
            journal = ShotLog.forRecording(file);
            baseName = file.getName().replace(".jsonl", "");
        } catch (IOException | RuntimeException e) {
            fault = "Journal unavailable: " + e;
        }
        flight = new FlightRecorder(directory, true, mode, journal == null ? "unavailable" : journal.currentRun, baseName);
        pollen.setDiagnostics(flight);
        nectar.setDiagnostics(flight);
    }

    public void gates(String state, String feed, CellGate cell) {
        flight.gates(state, feed, cell);
    }

    public void sample(Robot robot, DriveSignal drive, WheelPowers powers, double collector,
                       ShotTheory pollenModel, ShotTheory nectarModel) {
        if (closed) return;
        long now = System.nanoTime() / 1_000_000;
        begin(now);
        flight.models(pollenModel, nectarModel);
        flight.matchContext(robot.alliance.name(), robot.pinpointStatus(), robot.getPos(),
                robot.batteryVolts(), drive, powers, collector, startMs);
        flight.aim(robot.currentAim() ? robot.hiveAim().rangeIn(true) : Double.NaN,
                robot.currentAim() ? robot.hiveAim().rangeIn(false) : Double.NaN,
                robot.pollenTurret.headingCommandOrNull(), robot.nectarTurret.headingCommandOrNull());
        double nectarDuty = robot.kickerDuty(false);
        if (intakeDue(now, collector, nectarDuty)) {
            long before = System.nanoTime();
            collectorTicks = read(robot.collector::centerTicksPerSec);
            collectorAmps = read(robot.collector::centerAmps);
            nectarTicks = read(robot.sorter::nectarTicksPerSec);
            nectarAmps = read(robot.sorter::nectarAmps);
            readMs = (System.nanoTime() - before) / 1e6;
        }
        flight.intake(nectarDuty, intakeMs - startMs, readMs, collectorTicks, collectorAmps, nectarTicks, nectarAmps);
        sampleWheel(robot, pollen, pollenModel);
        sampleWheel(robot, nectar, nectarModel);
        robot.telemetry.addData("Shot journal", status());
        robot.telemetry.addData("Flight CSV", flight.status());
        robot.telemetry.addData("Video clock (ms)", now - startMs);
        robot.telemetry.addData("Last flywheel dip", lastEvent);
        robot.telemetry.addData("Collector / Speed (ticks/s)", display(collectorTicks));
        robot.telemetry.addData("Collector / Current (A)", display(collectorAmps));
        robot.telemetry.addData("Nectar / Kicker speed (ticks/s)", display(nectarTicks));
        robot.telemetry.addData("Nectar / Kicker current (A)", display(nectarAmps));
        if (robot.pollenTurret.isEnabled())
            robot.telemetry.addData("Pollen / Motor current (A)", Double.isFinite(pollen.currentAmps())
                    ? pollen.currentAmps() : "Unavailable");
        if (robot.nectarTurret.isEnabled())
            robot.telemetry.addData("Nectar / Motor current (A)", Double.isFinite(nectar.currentAmps())
                    ? nectar.currentAmps() : "Unavailable - no detection");
    }

    // One shared sample for both shooter rows. Keep 500 ms of coast-down before idling.
    boolean intakeDue(long now, double collector, double nectar) {
        boolean change = collector != lastCollectorDuty || nectar != lastNectarDuty;
        if (collector != 0 || nectar != 0 || change) fastUntilMs = now + 500;
        if (!change && intakeMs >= 0 && now - intakeMs < (now < fastUntilMs ? 40 : 250)) return false;
        intakeMs = now;
        lastCollectorDuty = collector;
        lastNectarDuty = nectar;
        return true;
    }

    static double read(DoubleSupplier channel) {
        try {
            double value = channel.getAsDouble();
            return Double.isFinite(value) ? value : Double.NaN;
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    private static Object display(double value) { return Double.isFinite(value) ? value : "Unavailable"; }

    private void sampleWheel(Robot robot, ShotRecorder recorder, ShotTheory model) {
        try {
            Shot shot = recorder.sample(robot, 0, false);
            if (shot != null) record(shot, model);
            recorder.finishTraces(this::finish, false);
        } catch (IOException | RuntimeException e) {
            fault = "Sample failed: " + e;
        }
    }

    String status() {
        return saved + "/" + detected + " saved" + (fault == null ? "" : " | " + fault);
    }

    void begin(long now) {
        if (startMs < 0) startMs = now;
    }

    void record(Shot shot, ShotTheory model) {
        shot.eventNumber = ++detected;
        shot.videoMs = shot.sampleMs - startMs;
        lastEvent = "#" + detected + " " + shot.wheel + " @ " + shot.videoMs + " ms";
        shot.opMode = mode;
        shot.theoryFps = null; // Do not use the legacy flat-flight calculation.
        if (model != null) model.recordPrediction(shot);
        enqueue(() -> {
            journal.append(shot);
            saved++;
        });
    }

    void finish(String id, double[][] speed, double[][] current) {
        enqueue(() -> journal.finishTrace(id, speed, current));
    }

    private interface Write { void run() throws IOException; }

    private void enqueue(Write write) {
        if (journal == null) return;
        try {
            writer.execute(() -> {
                try {
                    write.run();
                } catch (IOException | RuntimeException e) {
                    fault = "Journal write failed: " + e;
                    RobotLog.ee("MatchRecording", e, "Shot or trace not saved");
                }
            });
        } catch (RejectedExecutionException full) {
            fault = "Journal queue full: shot or trace dropped";
        }
    }

    // After outputs stop: submit partial traces and give the writer a bounded drain window.
    public void close() {
        if (closed) return;
        closed = true;
        flight.close();
        try {
            pollen.finishTraces(this::finish, true);
            nectar.finishTraces(this::finish, true);
        } catch (IOException | RuntimeException e) {
            fault = "Final trace failed: " + e;
        } finally {
            writer.shutdown();
        }
        try {
            if (!writer.awaitTermination(300, TimeUnit.MILLISECONDS))
                RobotLog.ww("MatchRecording", "Journal still draining: " + status());
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
