package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.HiveAim;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.WallStart;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.FlightRecorder;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotAdvisor;
import org.firstinspires.ftc.teamcode.training.ShotLog;
import org.firstinspires.ftc.teamcode.training.ShotRecorder;
import org.firstinspires.ftc.teamcode.training.ShotRun;
import org.firstinspires.ftc.teamcode.training.SpotterServer;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.util.Collections;
import java.util.Locale;
import java.util.Scanner;

@Config
@TeleOp(name = "Shot Lab - Auto Collect", group = "Calibration")
public final class AutoShotLab extends OpMode {
    // No assumed hardware clearance. Per-mechanism settings sampled only at START.
    public static double POLLEN_MAX_TARGET_FPS = 0, NECTAR_MAX_TARGET_FPS = 0;
    public static int POLLEN_PULSE_MS = 0, NECTAR_PULSE_MS = 0;

    private Robot robot;
    private boolean allianceReleased;
    private WallStart wall;
    private ShotLog log;
    private SpotterServer server;
    private ShotRecorder recorder;
    private FlightRecorder flight;
    private WheelPowers powers = WheelPowers.ZERO;
    private boolean fresh;
    private ShotRun run;
    private ShotAdvisor.Target target;
    private Turret turret;
    private boolean pollen = true;
    private String pairing, published = "";
    private long lastFieldNs;

    @Override public void init() {
        try {
            flight = new FlightRecorder(new File(AppUtil.FIRST_FOLDER, "shot-flights"));
        } catch (RuntimeException error) {
            RobotLog.ee("AutoShotLab", error, "Cannot start flight recorder");
        }
        try {
            log = new ShotLog(ShotLog.file());
            server = new SpotterServer(null, 8181, name -> {
                try (InputStream in = hardwareMap.appContext.getAssets().open("spotter/" + name);
                     Scanner scanner = new Scanner(in, "UTF-8").useDelimiter("\\A")) {
                    return scanner.next();
                }
            }, log, false);
            server.start(3000, false);
            pairing = "Hub IP :8181";
        } catch (IOException | RuntimeException error) {
            if (server != null) server.stop();
            server = null;
            pairing = "Cannot start: " + error;
        }
    }

    @Override public void init_loop() {
        telemetry.addData("Spotter", pairing);
        telemetry.addData("Flight", flight == null ? "Unavailable" : flight.status());
        if (server == null) return;
        if (robot == null) {
            telemetry.addLine("Place at wall FIRST. Left: RED B1 | Right: BLUE E6. Auto-seeds once.");
            telemetry.addLine("Interior: hold BOTH bumpers while choosing to keep existing pose");
            boolean red = gamepad1.dpad_left, blue = gamepad1.dpad_right;
            if (!red && !blue) allianceReleased = true;
            if (allianceReleased && red != blue) {
                boolean keepPose = gamepad1.left_bumper && gamepad1.right_bumper;
                robot = new Robot(hardwareMap, telemetry, red ? Robot.Alliance.RED : Robot.Alliance.BLUE);
                if (!keepPose) wall = new WallStart(robot.alliance);
            }
        } else {
            robot.updateSensors();
            fresh = true;
            String event = "INIT";
            if (gamepad1.xWasPressed()) pollen = !pollen;
            if (wall != null) {
                if (wall.seedOnce(robot.hasFieldPose(), robot::trySetPos))
                    event = wall.seeded() ? "WALL_REFERENCE" : "WALL_WRITE_FAILED";
                telemetry.addData("Rear flush", "%s wall, left gap %.1f in | F %.1f, %.1f, %.0f°",
                        wall.xIn > 0 ? "B1 audience" : "E6 scoring", WallStart.LEFT_GAP, wall.xIn, wall.yIn, wall.headingDeg);
                telemetry.addData("Start", wall.writeFailed() ? "Write failed | STOP and re-init"
                        : !wall.seeded() ? "Waiting for Pinpoint to seed once"
                        : !robot.hasFieldPose() ? "Waiting for live readback"
                        : wall.matches(x(), y(), robot.getHeadingDeg()) ? "Wall seeded | verify physical pose"
                        : "Tracking | off wall pose, do not START");
            } else {
                telemetry.addData("Start", "Interior | keeping existing pose");
            }
            trace(event);
            displayField();
            if (robot.hasFieldPose()) telemetry.addData("Live F (in, deg)", "%.1f, %.1f, %.1f", x(), y(), robot.getHeadingDeg());
            else telemetry.addData("Pinpoint", robot.pinpointStatus());
            telemetry.addData("X selects wheel", robot.alliance + (pollen ? " POLLEN" : " NECTAR"));
            telemetry.addData("Verify max target ft/s, pulse ms", "%.1f, %d",
                    pollen ? POLLEN_MAX_TARGET_FPS : NECTAR_MAX_TARGET_FPS,
                    pollen ? POLLEN_PULSE_MS : NECTAR_PULSE_MS);
        }
    }

    private double x() { return robot.hasFieldPose() ? robot.getPos().getX(DistanceUnit.INCH) : Double.NaN; }
    private double y() { return robot.hasFieldPose() ? robot.getPos().getY(DistanceUnit.INCH) : Double.NaN; }
    private double forward() { return pollen ? HiveAim.POLLEN_FORWARD_IN : HiveAim.NECTAR_FORWARD_IN; }
    private double left() { return pollen ? HiveAim.POLLEN_LEFT_IN : HiveAim.NECTAR_LEFT_IN; }

    private void trace(String event) {
        if (flight != null && robot != null)
            flight.sample(robot, run, wall, pollen ? Shot.Wheel.POLLEN : Shot.Wheel.NECTAR,
                    event, fresh, gamepad1.left_bumper, server.spotterPresent(), powers);
    }

    @Override public void start() {
        if (robot == null || server == null) { requestOpModeStop(); return; }
        robot.updateSensors();
        boolean audience = x() > 0;
        turret = pollen ? robot.pollenTurret : robot.nectarTurret;
        double seed = turret.flywheelSurfaceFeetPerSecond(turret.targetRPM());
        target = new ShotAdvisor.Target(pollen ? Shot.Wheel.POLLEN : Shot.Wheel.NECTAR,
                robot.alliance.name(), audience ? "Audience" : "Non-audience",
                audience ? HiveAim.CELL_X_IN : -HiveAim.CELL_X_IN,
                robot.alliance == Robot.Alliance.RED ? -HiveAim.CELL_Y_IN : HiveAim.CELL_Y_IN,
                forward(), left(), Math.min(seed, pollen ? POLLEN_MAX_TARGET_FPS : NECTAR_MAX_TARGET_FPS));
        recorder = new ShotRecorder(target.wheel);
        run = new ShotRun(log, target, pollen ? POLLEN_PULSE_MS : NECTAR_PULSE_MS, wall);
        if (wall != null && !wall.seeded()) run.abort("Wall not seeded during INIT");
        if (!robot.hasFieldPose() || x() == 0) run.abort("No starting quadrant");
        if (wall != null && !wall.matches(x(), y(), robot.getHeadingDeg())) run.abort("Wall readback mismatch");
        server.started();
        fresh = true;
        trace("START");
    }

    @Override public void loop() {
        if (run == null) return;
        try {
            fresh = false;
            step();
            trace(null);
            display();
        } catch (IOException | RuntimeException error) {
            run.abort("Hardware or journal error: " + error);
            robot.stopOutputs();
            powers = WheelPowers.ZERO;
            trace(null);
            RobotLog.ee("AutoShotLab", error, "Attempt stopped");
            requestOpModeStop();
        }
    }

    private void step() throws IOException {
        boolean cancel = gamepad1.bWasPressed() || gamepad1.b
                || Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > .18
                || Math.hypot(gamepad1.right_stick_x, gamepad1.right_stick_y) > .18;
        if (cancel) run.abort("Driver abort");
        if (server.storageFailed()) run.abort("Spotter storage fault");
        if (forward() != target.forward || left() != target.left) run.abort("Pivot changed");
        if (run.active() && !gamepad1.left_bumper) run.abort("Enable released");
        if (run.phase() == ShotRun.Phase.ABORTED) {
            stopAttempt(null);
            // Keep observing after the latched stop, without ticking the controller.
            robot.updateSensors();
            fresh = true;
            return;
        }

        robot.updateSensors();
        fresh = true;
        if (!run.active() && recorder.coast(turret, log)) return;
        boolean driver = gamepad1.getGamepadId() >= 0 && NetworkConnectionHandler.getInstance().isPeerConnected();
        double fps = run.spinning() ? turret.flywheelSurfaceFeetPerSecond(turret.getShooterRPM()) : 0;
        run.tick(System.nanoTime()/1_000_000, x(), y(), robot.getHeadingDeg(), fps,
                driver, server.spotterPresent(), gamepad1.left_bumper, gamepad1.a, cancel);
        if (!run.active()) {
            stopAttempt(null);
            return;
        }
        powers = robot.driveRobotRelative(run.drive());
        if (!run.spinning()) return;

        turret.setTargetRPM(run.plan().speedFps / turret.flywheelSurfaceFeetPerSecond(1));
        robot.aimAtAllianceHive();
        double required = pollen ? robot.hiveAim().pollenDegrees() : robot.hiveAim().nectarDegrees();
        if (!target.cell.equals(robot.hiveAim().side()) || !Double.isFinite(required)
                || Math.abs(required - turret.getHeadingTargetDegrees()) > 1
                || Math.abs(turret.flywheelSurfaceFeetPerSecond(turret.targetRPM()) - run.plan().speedFps) > .01) {
            run.abort("Check aim or target");
            stopAttempt(null);
            return;
        }
        if (!server.spotterPresent() || !gamepad1.left_bumper || gamepad1.b) {
            run.abort("Enable or link lost");
            stopAttempt(null);
            return;
        }
        turret.setEnabled(true);
        robot.feedShooters(run.phase() == ShotRun.Phase.FEED);
        robot.updateMechanisms();
        Shot event = recorder.sample(robot, 0, true);
        if (event != null) stopAttempt(event);
    }

    private void stopAttempt(Shot event) throws IOException {
        robot.stopOutputs();
        powers = WheelPowers.ZERO;
        if (event != null) {
            log.append(event);
            run.recorded(event);
        }
    }

    private void displayField() {
        long now = System.nanoTime();
        if (lastFieldNs != 0 && now - lastFieldNs < 50_000_000L) return;
        lastFieldNs = now;
        Pose2D waypoint = null;
        if (wall != null && (run == null || run.staging())) {
            waypoint = new Pose2D(DistanceUnit.INCH, wall.stageXIn, wall.yIn, AngleUnit.DEGREES, wall.headingDeg);
        } else if (run != null && run.plan() != null) {
            ShotAdvisor.Advice plan = run.plan();
            waypoint = new Pose2D(DistanceUnit.INCH, plan.xIn, plan.yIn, AngleUnit.DEGREES, plan.headingDeg);
        }
        robot.telemetry.drawLocalization(robot.getPos(), waypoint, run == null ? "INIT" : run.phase().name(),
                robot.pinpointStatus(), run == null ? DriveSignal.ZERO : run.drive());
        robot.telemetry.updateDashboard();
    }

    private void display() {
        displayField();
        String state = run.phase() + " | " + run.status();
        if (!state.equals(published)) {
            server.advise(state, run.phase() == ShotRun.Phase.READY
                    ? Collections.singletonList(target) : Collections.emptyList());
            published = state;
        }
        telemetry.addData("Auto Collect", state);
        telemetry.addData("Flight", flight == null ? "Unavailable" : flight.status());
        telemetry.addData("Spotter", pairing + (server.spotterPresent() ? " | connected" : " | offline"));
        telemetry.addData("Locked", target.wheel + " " + target.alliance + " " + target.cell);
        if (wall != null && run.staging())
            telemetry.addData("Stage F (in, deg)", "%.1f, %.1f, %.0f", wall.stageXIn, wall.yIn, wall.headingDeg);
        telemetry.addData("Live F (in, deg)", "%.1f, %.1f, %.1f", x(), y(), robot.getHeadingDeg());
        ShotAdvisor.Advice plan = run.plan();
        if (plan != null && run.phase() != ShotRun.Phase.ABORTED) {
            telemetry.addData("Plan F (in, deg)", String.format(Locale.US, "%.1f, %.1f, %.1f | %d ft/s",
                    plan.xIn, plan.yIn, plan.headingDeg, plan.speedFps));
            telemetry.addData("Why", plan.reason);
        }
        telemetry.addLine("Abort: B / stick / release LB during attempt / DS STOP");
    }

    @Override public void stop() {
        try {
            if (robot != null) robot.stop();
            powers = WheelPowers.ZERO;
            fresh = false;
            trace("STOP");
        } finally {
            if (flight != null) flight.close();
            if (server != null) server.stop();
            if (recorder != null) {
                try {
                    recorder.finishTraces(log, true);
                } catch (IOException error) {
                    RobotLog.ee("AutoShotLab", error, "Pending attempt not saved");
                }
            }
        }
    }
}
