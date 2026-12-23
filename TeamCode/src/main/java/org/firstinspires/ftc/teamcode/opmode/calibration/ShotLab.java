package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.MatchPose;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.ShotLog;
import org.firstinspires.ftc.teamcode.training.ShotRecorder;
import org.firstinspires.ftc.teamcode.training.ShotReview;
import org.firstinspires.ftc.teamcode.training.SpotterServer;
import org.firstinspires.ftc.teamcode.training.ShotAdvisor;
import org.firstinspires.ftc.teamcode.HiveAim;
import java.util.Collections;

import java.io.IOException;
import java.io.InputStream;
import java.util.Locale;
import java.util.Scanner;

@TeleOp(name = "Shot Lab", group = "Calibration")
public final class ShotLab extends OpMode {
    private final ShotRecorder pollenRecorder = new ShotRecorder(Shot.Wheel.POLLEN);
    private final ShotRecorder nectarRecorder = new ShotRecorder(Shot.Wheel.NECTAR);
    private Robot robot;
    private ShotLog log;
    private ShotReview review;
    private SpotterServer server;
    private String pairing;
    private String adviceContext="";
    private double pollenSeed, nectarSeed;
    private long fittedLabels;
    private ShotCurve pollen, nectar;
    private boolean usePollen = true, running, follow, reviewing, up;
    private boolean previousRB, previousStick;
    private double trim, offset;
    private String status = "Ready", lastCell = "";

    @Override public void init() {
        try {
            log = new ShotLog(ShotLog.file());
            review = new ShotReview(log);
            refit();
        } catch (IOException | RuntimeException e) {
            status = "Cannot open shots: " + e;
            log = null;
            return;
        }
        try {
            String pin=Integer.toString(100000+new java.security.SecureRandom().nextInt(900000));
            server=new SpotterServer(null,8181,name->{
                try (InputStream in=hardwareMap.appContext.getAssets().open("spotter/"+name);
                     Scanner scanner=new Scanner(in,"UTF-8").useDelimiter("\\A")) {
                    return scanner.next();
                }
            },log,pin,false);
            server.start(3000,false);
            pairing="Hub IP :8181  •  PIN "+pin;
        } catch (IOException | RuntimeException error) {
            if (server != null) server.stop();
            server = null;
            pairing="Browser unavailable: "+error.getMessage();
        }
    }

    @Override public void init_loop() {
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
        if (log.labels()!=fittedLabels) refit();
        robot.updateSensors();
        boolean layoutChanged = gamepad1.right_stick_button && !previousStick;
        if (layoutChanged) {
            reviewing = !reviewing;
            running = false;
            up = false;
            ShotReview.clearButtons(gamepad1);
            ShotReview.clearButtons(gamepad2);
        }
        previousStick = gamepad1.right_stick_button;
        boolean toggle = !layoutChanged && gamepad1.right_bumper && !previousRB;
        previousRB = gamepad1.right_bumper;
        boolean mark = false;
        int step = 0;
        if (!reviewing) {
            if (gamepad1.xWasPressed() && !running) {
                usePollen = !usePollen;
                trim = offset = 0;
                up = false;
            }
            if (toggle) running = !running;
            if (gamepad1.aWasPressed()) { follow = !follow; offset = 0; }
            if (gamepad1.yWasPressed()) up = !up;
            if (gamepad1.bWasPressed()) { trim = offset = 0; }
            mark = gamepad1.leftBumperWasPressed();
            step = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
            int yaw = (gamepad1.dpadLeftWasPressed() ? 1 : 0) - (gamepad1.dpadRightWasPressed() ? 1 : 0);
            trim = Range.clip(trim + yaw, -15, 15);
        }

        robot.driveRobotRelative(reviewing ? DriveSignal.ZERO : new DriveSignal(
                -axis(gamepad1.left_stick_y), -axis(gamepad1.left_stick_x), -axis(gamepad1.right_stick_x)));
        robot.pollenTurret.setEnabled(running && usePollen);
        robot.nectarTurret.setEnabled(running && !usePollen);
        active().useShotCurve(follow ? curve() : null);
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
        if (!cell.equals(lastCell)) up = false;
        lastCell = cell;
        updateAdvice(cell);
        robot.collect(reviewing ? 0 : axis(gamepad1.left_trigger));
        robot.feedShooters(running && gamepad1.right_trigger > .05);
        robot.updateMechanisms();

        try {
            record(pollenRecorder.sample(robot, trim, up, mark && usePollen));
            record(nectarRecorder.sample(robot, trim, up, mark && !usePollen));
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
            robot.setShootersEnabled(false);
            robot.feedShooters(false);
            robot.updateMechanisms();
            status = "Save failed: " + error;
        }
        display();
    }

    // Publish only driver context. Search runs on the browser request thread, not the drive loop.
    private void updateAdvice(String cell) {
        if (server==null) return;
        String hold=reviewing ? "Resume Drive for suggestions" : cell.isEmpty() ? "Check field pose"
                : !up ? "Confirm the raised CELL with Y" : trim!=0 ? "Clear aim trim with B" : "";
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
        robot.telemetry.addData("Shot Spotter",pairing);
        robot.telemetry.addData("Shot Lab", reviewing ? "REVIEW | LB export | R3 resume"
                : "DRIVE | X wheel (off) | RB spin | RT feed | R3 review");
        robot.telemetry.addData("Journal", status + " | bad rows " + log.unreadable());
        review.display(robot.telemetry);
        if (!reviewing) {
            robot.telemetry.addData("Training", String.format(Locale.US, "%s | %s | trim %+.0f deg | %s",
                    usePollen ? "Pollen" : "Nectar", !follow ? "Manual" :
                            active().usingLearnedSpeed() ? "Follow " + offset + " ft/s" : "Follow: manual fallback",
                    trim, up ? "UP confirmed" : "Y: confirm UP"));
            robot.telemetry.addData("Driver", "A follow | D-pad speed/aim | B clear offsets | LB mark");
        }
        Shot selected = review.selected();
        ShotCurve.Row row = null;
        if (reviewing && selected != null && selected.rangeIn != null) {
            row = (selected.wheel == Shot.Wheel.POLLEN ? pollen : nectar).at(selected.rangeIn);
        } else if (!reviewing && robot.hasFieldPose()) {
            row = curve().at(robot.hiveAim().rangeIn(usePollen));
        }
        robot.telemetry.addData("Range group", row == null ? "No samples here" :
                row.range + " in | made " + row.successes + " missed " + row.failures
                        + " unknown " + (row.total - row.successes - row.failures) + " eligible " + row.eligible);
        StringBuilder bands = new StringBuilder();
        if (row != null) {
            for (double[] band : row.bands) bands.append(String.format(Locale.US,
                    "%.1f-%.1f (width %.1f) ", band[0], band[1], band[2]));
        }
        robot.telemetry.addData("Bands (ft/s)", bands.length() == 0 ? "Unsupported - manual RPM" :
                bands + String.format(Locale.US, "baseline %.1f", row.target));
        if (row != null && row.target != null) robot.telemetry.addData("Lab / Baseline (ft/s)", row.target);
        if (row != null) {
            StringBuilder evidence = new StringBuilder();
            for (ShotCurve.Trials t : row.trials) evidence.append(String.format(Locale.US,
                    "%d: %d/%d [%.0f-%.0f%%] ", t.speed, t.makes.size(), t.attempts, 100*t.low, 100*t.high));
            robot.telemetry.addData("ft/s: makes/trials [95%]", evidence.toString());
        }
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
        if (robot != null) robot.stop();
        if (server != null) server.stop();
        if (log == null) return;
        try {
            record(pollenRecorder.flush());
            record(nectarRecorder.flush());
            pollenRecorder.finishTraces(log,true);
            nectarRecorder.finishTraces(log,true);
        } catch (IOException e) {
            com.qualcomm.robotcore.util.RobotLog.ee("ShotLab", e, "Pending event not saved");
        }
    }
}
