package org.firstinspires.ftc.teamcode.opmode.calibration;

import android.content.SharedPreferences;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.MatchPose;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.FlightRecorder;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.ShotLog;
import org.firstinspires.ftc.teamcode.training.ShotRecorder;
import org.firstinspires.ftc.teamcode.training.ShotReview;
import org.firstinspires.ftc.teamcode.training.SpotterServer;
import org.firstinspires.ftc.teamcode.training.ShotAdvisor;
import org.firstinspires.ftc.teamcode.HiveAim;
import java.util.Collections;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.util.Locale;
import java.util.Scanner;

@TeleOp(name = "Shot Lab", group = "Calibration")
public final class ShotLab extends OpMode {
    private static final double PROCESS_COLLECTOR_DUTY = .65;
    private boolean lbReleased;
    private final ShotRecorder pollenRecorder = new ShotRecorder(Shot.Wheel.POLLEN, true);
    private final ShotRecorder nectarRecorder = new ShotRecorder(Shot.Wheel.NECTAR);
    private FlightRecorder diagnostics;
    private Robot robot;
    private ShotLog log;
    private ShotReview review;
    private SpotterServer server;
    private String pairing;
    private String adviceContext="";
    private double pollenSeed, nectarSeed;
    private long fittedLabels;
    private ShotCurve pollen, nectar;
    private boolean usePollen = true, running, follow, reviewing;
    private boolean previousRB, previousStick;
    private double trim, offset;
    private String status = "Ready";

    @Override public void init() {
        try {
            log = new ShotLog(ShotLog.file(), new File(AppUtil.FIRST_FOLDER, "shot-flights"));
            SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("shot-lab-follow", 0);
            log.enableRunSelection(prefs.getStringSet("excluded", Collections.emptySet()),
                    ids -> prefs.edit().putStringSet("excluded", ids).apply());
            review = new ShotReview(log);
            refit();
        } catch (IOException | RuntimeException e) {
            status = "Cannot open shots: " + e;
            log = null;
            return;
        }
        try {
            diagnostics = FlightRecorder.detectorLog(new File(AppUtil.FIRST_FOLDER, "shot-flights"));
            pollenRecorder.setDiagnostics(diagnostics);
            nectarRecorder.setDiagnostics(diagnostics);
        } catch (RuntimeException failure) {
            com.qualcomm.robotcore.util.RobotLog.ee("ShotLab", failure, "Detector CSV unavailable");
        }
        try {
            server=new SpotterServer(null,8181,name->{
                try (InputStream in=hardwareMap.appContext.getAssets().open("spotter/"+name);
                     Scanner scanner=new Scanner(in,"UTF-8").useDelimiter("\\A")) {
                    return scanner.next();
                }
            },log,false);
            server.start(3000,false);
            pairing="Hub IP :8181";
        } catch (IOException | RuntimeException error) {
            if (server != null) server.stop();
            server = null;
            pairing="Browser unavailable: "+error.getMessage();
        }
    }

    @Override public void init_loop() {
        telemetry.addData("Detector CSV", diagnostics == null ? "Unavailable" : diagnostics.status());
        if (pairing!=null) telemetry.addData("Shot Spotter",pairing);
        if (log == null) telemetry.addLine(status);
        else if (robot == null) {
            telemetry.addLine("Choose alliance: D-pad left RED | right BLUE");
            if (gamepad1.dpad_left || gamepad1.dpad_right)
                robot = new Robot(hardwareMap, telemetry, gamepad1.dpad_left ? Robot.Alliance.RED : Robot.Alliance.BLUE);
        } else {
            robot.updateSensors();
            if (gamepad1.yWasPressed()) robot.useKnownReference();
            telemetry.addData("Reference (Y to apply)", MatchPose.REFERENCE_ALLIANCE_X_IN_Y_IN_DEG);
            telemetry.addData("Check field pose", robot.hasFieldPose() ? robot.getPos().toString() : "No pose");
            telemetry.addData("Alliance", robot.alliance);
            telemetry.addData("Journal", ShotLog.file().getAbsolutePath());
            telemetry.addData("Shots", log.size());
        }
        telemetry.update();
    }

    @Override public void start() {
        if (robot == null) { requestOpModeStop(); return; }
        pollenSeed=robot.pollenTurret.flywheelSurfaceFeetPerSecond(robot.pollenTurret.targetRPM());
        nectarSeed=robot.nectarTurret.flywheelSurfaceFeetPerSecond(robot.nectarTurret.targetRPM());
        if (server != null) server.started();
        previousRB = gamepad1.right_bumper;
        previousStick = gamepad1.right_stick_button;
        ShotReview.clearButtons(gamepad1);
        ShotReview.clearButtons(gamepad2);
    }

    private void refit() {
        fittedLabels = log.labels();
        pollen = log.fit(Shot.Wheel.POLLEN);
        nectar = log.fit(Shot.Wheel.NECTAR);
    }

    private void record(Shot shot) throws IOException {
        if (shot == null) return;
        if (shot.rangeIn != null) {
            ShotCurve model = shot.wheel == Shot.Wheel.POLLEN ? pollen : nectar;
            double estimate = model.predict(shot.rangeIn);
            if (Double.isFinite(estimate)) shot.modelFps = estimate;
        }
        log.append(shot);
        refit();
        status = "Saved #" + log.size() + " " + shot.wheel + " " + shot.source;
    }

    @Override public void loop() {
        if (robot == null) return;
        robot.updateSensors();
        boolean layoutChanged = gamepad1.right_stick_button && !previousStick;
        if (layoutChanged) {
            reviewing = !reviewing;
            running = false;
            ShotReview.clearButtons(gamepad1);
            ShotReview.clearButtons(gamepad2);
        }
        previousStick = gamepad1.right_stick_button;
        boolean toggle = !layoutChanged && gamepad1.right_bumper && !previousRB;
        previousRB = gamepad1.right_bumper;
        if (reviewing || layoutChanged) lbReleased = false;
        else if (!gamepad1.left_bumper) lbReleased = true;
        boolean processAll = lbReleased && gamepad1.left_bumper;
        int step = 0;
        if (!reviewing) {
            if (gamepad1.xWasPressed() && !running) {
                usePollen = !usePollen;
                trim = offset = 0;
            }
            if (toggle) running = !running;
            if (gamepad1.aWasPressed()) { follow = !follow; offset = 0; }
            if (gamepad1.bWasPressed()) { trim = offset = 0; }
            step = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
            int yaw = (gamepad1.dpadLeftWasPressed() ? 1 : 0) - (gamepad1.dpadRightWasPressed() ? 1 : 0);
            trim = Range.clip(trim + yaw, -15, 15);
        }

        // Lock the selection before applying a newly enabled flywheel's first setpoint.
        if (running) log.setSpinning(true);
        if (log.labels()!=fittedLabels) refit();
        robot.driveRobotRelative(reviewing ? DriveSignal.ZERO : new DriveSignal(
                -axis(gamepad1.left_stick_y), -axis(gamepad1.left_stick_x), -axis(gamepad1.right_stick_x)));
        robot.pollenTurret.setEnabled(running && usePollen);
        robot.nectarTurret.setEnabled(running && !usePollen);
        active().useTrainingCurve(follow ? curve() : null);
        active().setExplorationFps(offset);
        if (!reviewing) robot.aimAtAllianceHive(trim);
        if (step != 0) {
            if (active().usingLearnedSpeed()) {
                offset = Range.clip(offset + .5 * step, -5, 5);
                active().setExplorationFps(offset);
                robot.aimAtAllianceHive(trim);
            } else active().adjustSpeed(step);
        }
        String cell = robot.hasFieldPose() ? robot.hiveAim().side() : "";
        updateAdvice(cell);
        robot.collect(reviewing ? 0 : processAll ? PROCESS_COLLECTOR_DUTY : axis(gamepad1.left_trigger));
        robot.feedShooters(running && gamepad1.right_trigger > .05);
        robot.updateMechanisms(processAll);
        if (!running) log.setSpinning(false);
        if (server != null) {
            String source = !follow ? "Manual" : !active().usingLearnedSpeed() ? "Follow · manual fallback"
                    : Double.isFinite(curve().predict(robot.hiveAim().rangeIn(usePollen)))
                    ? "Follow · supported band" : "Follow · provisional";
            server.driverStatus(reviewing ? "Review" : source, usePollen ? "POLLEN" : "NECTAR",
                    active().flywheelSurfaceFeetPerSecond(active().targetRPM()), running);
        }

        try {
            // Manual shots have no tilt measurement. The spotter confirms the CELL at review.
            record(pollenRecorder.sample(robot, trim, false));
            record(nectarRecorder.sample(robot, trim, false));
            pollenRecorder.finishTraces(log,false);
            nectarRecorder.finishTraces(log,false);
            boolean exportRequested = reviewing && gamepad1.leftBumperWasPressed();
            if (review.edit(reviewing ? gamepad1 : gamepad2)) {
                refit();
                status = "Label saved; model updated";
            }
            if (exportRequested) export();
        } catch (IOException | RuntimeException error) {
            running = false;
            lbReleased = false;
            robot.stopOutputs();
            status = "Save failed: " + error;
        }
        display();
    }

    // Publish only driver context. Search runs on the browser request thread, not the drive loop.
    private void updateAdvice(String cell) {
        if (server==null) return;
        String hold=reviewing ? "Resume Drive for suggestions" : cell.isEmpty() ? "Check field pose"
                : trim!=0 ? "Clear aim trim with B" : "";
        double forward=usePollen ? HiveAim.POLLEN_FORWARD_IN : HiveAim.NECTAR_FORWARD_IN;
        double left=usePollen ? HiveAim.POLLEN_LEFT_IN : HiveAim.NECTAR_LEFT_IN;
        String key=hold+":"+cell+":"+usePollen+":"+forward+":"+left;
        if (key.equals(adviceContext)) return;
        adviceContext=key;
        if (!hold.isEmpty()) {
            server.advise(hold,Collections.emptyList());
            return;
        }
        server.advise("",Collections.singletonList(new ShotAdvisor.Target(
                usePollen ? Shot.Wheel.POLLEN : Shot.Wheel.NECTAR,robot.alliance.name(),cell,
                "Audience".equals(cell) ? HiveAim.CELL_X_IN : -HiveAim.CELL_X_IN,
                robot.alliance==Robot.Alliance.RED ? -HiveAim.CELL_Y_IN : HiveAim.CELL_Y_IN,
                forward,left,usePollen ? pollenSeed : nectarSeed)));
    }

    private static double axis(double n) { return Math.abs(n) < .05 ? 0 : n; }
    private Turret active() { return usePollen ? robot.pollenTurret : robot.nectarTurret; }
    private ShotCurve curve() { return usePollen ? pollen : nectar; }

    private void display() {
        robot.telemetry.addData("Detector CSV", diagnostics == null ? "Unavailable" : diagnostics.status());
        robot.telemetry.addData("Shot Spotter",pairing);
        robot.telemetry.addData("Shot Lab", reviewing ? "REVIEW | LB export | R3 resume"
                : "DRIVE | X wheel (off) | RB spin | RT feed | R3 review");
        robot.telemetry.addData("Journal", status + " | bad rows " + log.unreadable());
        review.display(robot.telemetry);
        if (!reviewing) {
            robot.telemetry.addData("Training", String.format(Locale.US, "%s | %s | trim %+.0f deg",
                    usePollen ? "Pollen" : "Nectar", !follow ? "Manual" :
                            active().usingLearnedSpeed() ? "Follow " + offset + " ft/s" : "Follow: manual fallback",
                    trim));
            robot.telemetry.addData("Driver", "LB hold: collector + both kickers | A follow | D-pad speed/aim | B clear offsets");
            robot.telemetry.addData("Shot Lab / Selected motor current (A)", usePollen
                    ? pollenRecorder.currentAmps() : nectarRecorder.currentAmps());
        }
        Shot selected = review.selected();
        ShotCurve.Row row = null;
        if (reviewing && selected != null && selected.rangeIn != null) {
            row = (selected.wheel == Shot.Wheel.POLLEN ? pollen : nectar).at(selected.rangeIn);
        } else if (!reviewing && robot.hasFieldPose()) {
            row = curve().at(robot.hiveAim().rangeIn(usePollen));
        }
        robot.telemetry.addData("Local evidence", row == null ? "Outside range or no pose" :
                String.format(Locale.US, "%.1f in | nearby made %d missed %d", row.range, row.successes, row.failures));
        StringBuilder bands = new StringBuilder();
        if (row != null) {
            for (double[] band : row.bands) bands.append(String.format(Locale.US,
                    "%.1f-%.1f (width %.1f) ", band[0], band[1], band[2]));
        }
        robot.telemetry.addData("Bands (ft/s)", bands.length() == 0 ? "No supported band" :
                bands + String.format(Locale.US, "baseline %.1f", row.target));
        if (!reviewing && row != null && row.target == null) {
            double seed = curve().trainingBaseline(row.range);
            if (Double.isFinite(seed)) robot.telemetry.addData("Lab / Provisional seed (ft/s)", seed);
        }
        if (row != null && row.target != null) robot.telemetry.addData("Lab / Baseline (ft/s)", row.target);
        ShotCurve.Estimate e = row == null ? null : row.best;
        robot.telemetry.addData("Estimated make probability", e == null ? "No evidence" :
                String.format(Locale.US, "%.0f%% at %.2f ft/s | approx %.0f–%.0f%% | %d nearby",
                        100*e.probability, e.speed, 100*e.low, 100*e.high, e.attempts));
        robot.updateTelemetry("Shot Lab");
    }

    private void export() throws IOException {
        try (InputStream input = hardwareMap.appContext.getAssets().open("shot-lab.html");
             Scanner scanner = new Scanner(input, "UTF-8").useDelimiter("\\A")) {
            log.export(AppUtil.getInstance().getSettingsFile("shot-lab.html"), scanner.next(), pollen, nectar);
            status = "Exported shot-lab.html";
        }
    }

    @Override public void stop() {
        if (diagnostics != null) diagnostics.close();
        if (robot != null) robot.stop();
        if (server != null) server.stop();
        if (log == null) return;
        try {
            pollenRecorder.finishTraces(log,true);
            nectarRecorder.finishTraces(log,true);
        } catch (IOException e) {
            com.qualcomm.robotcore.util.RobotLog.ee("ShotLab", e, "Pending event not saved");
        }
    }
}
