package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.CellGate;
import org.firstinspires.ftc.teamcode.PreloadAuto;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

abstract class BioBuzzAuto extends BioBuzzOpMode {
    private final PreloadAuto run;
    private final CellGate gate;
    private boolean ready, dry;
    private double delay;
    private long started;
    private long legStart;
    private long dryLoadUntil;
    private PreloadAuto.Phase lastPhase;

    BioBuzzAuto(Alliance alliance, Plan plan) {
        super(alliance);
        run = new PreloadAuto(alliance, plan);
        gate = new CellGate(alliance, run.start.getX(DistanceUnit.INCH) > 0);
    }

    @Override protected final void initializeFieldPose() {
        ready = robot.initializeAutoPose(run.start);
        if (gamepad1.a) dry = true;
        delay = PreloadAuto.DOWN_DELAY_SEC;
        robot.telemetry.addData("Required start", run.start);
        robot.checkCell(gate);
        if (run.plan == Plan.DOWN_PARK) {
            robot.telemetry.addData("DOWN delay (s)", delay);
            robot.telemetry.addData("DOWN", "Wait for UP estimate, then park even if unseen");
            robot.telemetry.addData("Park via", run.clear + " -> " + run.park);
        }
        robot.telemetry.addData("AUTO outputs", dry ? "DRY - inhibited until re-init" :
                "LIVE | remembers UP through tag loss | A for dry in INIT");
    }

    @Override public final void start() {
        started = System.nanoTime();
        // Keep this OpMode's confirmed INIT observation of the same fixed wall target.
        run.start(ready, delay);
    }

    @Override protected boolean outputsEnabled() { return !dry; }

    @Override protected final void updateCommands() {
        boolean online = NetworkConnectionHandler.getInstance().isPeerConnected();
        boolean targeting = run.phase() == PreloadAuto.Phase.WAIT || run.spin();
        boolean cellUp = targeting && robot.checkCell(gate);
        if (dry) {
            // Rehearse ordering only. No synthetic pose writes, control updates or flight samples.
            robot.telemetry.addData("DRY", "Simulated loads and waypoint arrivals | outputs inhibited");
            long ms = elapsedMs();
            Pose2D pose = preview(ms);
            if (run.feed() && ms - legStart >= 120 && cellUp) dryLoadUntil = ms + 200;
            run.tick(ms, robot.hasFieldPose() ? pose : null, online, true,
                    ms < dryLoadUntil ? .8 : 1, cellUp);
        } else {
            if (targeting && online && robot.hasFieldPose()) robot.aimWithTheory();
            double target = robot.pollenTurret.targetRPM();
            double ratio = targeting && target > 0 ? robot.pollenTurret.sampleRPM() / target : Double.NaN;
            run.tick(elapsedMs(), robot.getPos(), online,
                    robot.pollenTheory.inTravel() && robot.pollenTheory.targetFps() > 0, ratio, cellUp);
            robot.preloadOutputs(run.spin(), run.feed());
            robot.driveRobotRelative(run.drive());
            robot.recordGates(run.phase().name(), run.feedStatus() + " | loads " + run.loads()
                    + "/" + PreloadAuto.PRELOADS + " | pulses " + run.pulses(), targeting ? gate : null);
        }
        robot.telemetry.addData("Auto", run.phase() + " " + run.reason());
        robot.telemetry.addData("Feed gate", run.feedStatus());
        robot.telemetry.addData("Feed / Active (0-1)", run.feed() ? 1 : 0);
        robot.telemetry.addData("Elapsed (s)", elapsedMs() / 1000.0);
        robot.telemetry.addData("Feed attempts (not exits)", run.pulses());
        robot.telemetry.addData(dry ? "Simulated loads" : "Pollen loads (not exits)",
                run.loads() + "/" + PreloadAuto.PRELOADS);
        robot.telemetry.addData("Feed authorized", run.feed());
        robot.telemetry.addData("Drive request / Forward", run.drive().getForward());
        robot.telemetry.addData("Drive request / Left", run.drive().getLeft());
        robot.telemetry.addData("Drive request / CCW", run.drive().getCounterclockwise());
    }

    private long elapsedMs() { return (System.nanoTime() - started) / 1_000_000L; }

    private Pose2D preview(long ms) {
        if (lastPhase != run.phase()) {
            lastPhase = run.phase();
            legStart = ms;
        }
        boolean arrived = ms - legStart >= 500;
        if (lastPhase == PreloadAuto.Phase.CLEAR) return arrived ? run.clear : run.start;
        if (lastPhase == PreloadAuto.Phase.STRAFE) return arrived ? run.park : run.clear;
        return run.start;
    }
}
