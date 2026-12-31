package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PreloadAuto.Phase;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;
import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.opmode.competition.BlueDownPark;
import org.firstinspires.ftc.teamcode.opmode.competition.RedDownPark;

public final class PreloadAutoCheck {
    private static Pose2D pose(double x, double y, double h) {
        return new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, h);
    }

    private static void simulate(Alliance alliance, Plan plan, boolean shoot) {
        PreloadAuto a = new PreloadAuto(alliance, plan);
        boolean down = plan == Plan.DOWN_PARK;
        int side = alliance == Alliance.RED ? 1 : -1;
        double x = side * (down ? -62 : 62), y = -12 * side, h = x < 0 ? 0 : 180;
        assert Math.abs(a.start.getX(DistanceUnit.INCH) - x) < .01;
        assert Math.abs(a.start.getY(DistanceUnit.INCH) - y) < .01;
        assert Math.abs(a.start.getHeading(AngleUnit.DEGREES)) == h;
        HiveAim aim = new HiveAim();
        aim.update(a.start, alliance);
        ShotTheory p = new ShotTheory(true);
        p.update(aim);
        assert p.inTravel() && Math.abs(aim.pollenDegrees()) < .01;
        assert Math.abs(p.targetFps() - 41.23) < .02;
        a.start(true, 8);
        int feeds = 0;
        long feedStart = -1, lastEnd = -1;
        for (int ms = 0; ms <= 30000; ms += 20) {
            // Synthetic 200 ms recovery and 100 in/s per unit of drive power.
            double ratio = (lastEnd < 0 ? ms < 400 : ms - lastEnd < 200) ? .8 : 1;
            a.tick(ms, pose(x,y,h), true, p.inTravel(), ratio, shoot && (!down || ms >= 9000));
            assert a.phase() != Phase.ABORT : a.reason();
            if (down && ms < 8000) assert a.phase() == Phase.WAIT;
            if (!down && ms == 0) assert a.spin() && !a.feed();
            // cellUp is the already settled output of CellGate, not a raw tag observation.
            if (!shoot || (down && ms < 9000)) assert !a.feed();
            if (shoot && down && ms == 9000) assert a.feed();
            if (a.feed() && feedStart < 0) {
                assert ratio == 1 && a.spin() && ms >= lastEnd + 250;
                feedStart = ms;
                feeds++;
            }
            if (!a.feed() && feedStart >= 0) {
                assert ms - feedStart >= 250 && ms - feedStart < 270;
                lastEnd = ms;
                feedStart = -1;
            }
            double f = a.drive().getForward(), l = a.drive().getLeft();
            assert f >= 0 && f <= .20 && l <= 0 && l >= -.20;
            if (!down || a.spin() || a.finished()) assert f == 0 && l == 0;
            if (f > 0) assert a.phase() == Phase.CLEAR && l == 0;
            if (l < 0) assert a.phase() == Phase.STRAFE && Math.abs(x + 40 * side) < 1.1;
            x += side * f * 2;
            y += side * l * 2;
        }
        assert a.phase() == Phase.DONE;
        assert feeds == (shoot ? 4 : 0) && a.pulses() == feeds;
        assert a.loads() == feeds;
        if (down) assert Math.abs(x + 40 * side) < 1.1 && Math.abs(y + 58 * side) < 1.1;
    }

    private static void aborted(PreloadAuto run) {
        assert run.phase() == Phase.ABORT && !run.spin() && !run.feed();
        run.tick(20000, run.start, true, true, 1, true);
        assert run.phase() == Phase.ABORT && run.drive().getForward() == 0 && run.drive().getLeft() == 0;
    }

    private static void delayedLoads(boolean empty) {
        PreloadAuto a = new PreloadAuto(Alliance.RED, Plan.UP);
        a.start(true, 0);
        int lastPulse = -1, fourth = -1;
        for (int ms = 0; ms < 10000 && !a.finished(); ms += 20) {
            // First pulse cut short by camera loss. Every second pulse advances a
            // ball to the wheel 300 ms after transport stops.
            boolean up = ms < 380 || ms >= 800;
            boolean contact = !empty && lastPulse >= 0 && a.pulses() % 2 == 0
                    && ms - lastPulse >= 300 && ms - lastPulse < 500;
            boolean feeding = a.feed();
            a.tick(ms, a.start, true, true, contact ? .80 : 1, up);
            if (feeding && !a.feed()) lastPulse = ms;
            if (!up || contact) assert !a.feed();
            if (a.loads() == 4) {
                if (fourth < 0) fourth = ms;
                assert !a.feed();
                if (ms - fourth < 350) assert a.spin();
            }
        }
        if (empty) {
            assert a.pulses() == 5 && a.loads() == 0;
            aborted(a);
        } else assert a.phase() == Phase.DONE && a.pulses() == 8 && a.loads() == 4;
    }

    private static void replay(String file) throws java.io.IOException {
        PreloadAuto a = new PreloadAuto(Alliance.RED, Plan.UP);
        a.start(true, 0);
        // RedAuto-1798668358942: stop at the old shutdown; coast-down isn't a live dip.
        long ms = 0;
        for (String row : java.nio.file.Files.readAllLines(java.nio.file.Paths.get(file))) {
            String[] f = row.split(",");
            if (!f[4].equals("POLLEN")) continue;
            ms = Long.parseLong(f[38]);
            a.tick(ms, a.start, true, true, Double.parseDouble(f[7]) / Double.parseDouble(f[6]),
                    Boolean.parseBoolean(f[55]));
            if (ms >= 4207) break;
        }
        System.out.println("Red replay at " + ms + " ms: " + a.loads() + " loads, "
                + a.pulses() + " pulses, " + a.phase() + " " + a.reason());
        assert ms == 4207 && a.spin() && a.loads() == 1;
    }

    public static void main(String[] args) throws java.io.IOException {
        if (args.length > 0) replay(args[0]);
        delayedLoads(true);
        delayedLoads(false);
        assert RedDownPark.class.getAnnotation(Autonomous.class).preselectTeleOp().equals("RED TELEOP");
        assert BlueDownPark.class.getAnnotation(Autonomous.class).preselectTeleOp().equals("BLUE TELEOP");
        for (Alliance side : Alliance.values()) {
            simulate(side, Plan.UP, true);
            simulate(side, Plan.UP, false);
            simulate(side, Plan.DOWN_PARK, true);
            simulate(side, Plan.DOWN_PARK, false);
        }
        PreloadAuto wait = new PreloadAuto(Alliance.RED, Plan.UP);
        wait.start(true, 0);
        for (int ms=0; ms<=6000; ms+=50) {
            wait.tick(ms, wait.start, true, true, ms == 5500 ? .9 : 1, ms >= 5550);
            assert wait.feed() == (ms >= 5800);
            if (ms == 5400) assert wait.feedStatus().equals("Waiting for UP");
        }
        for (int failure = 0; failure < 8; failure++) {
            PreloadAuto a = new PreloadAuto(Alliance.RED, Plan.UP);
            a.start(failure != 0, 8);
            for (int ms = 0; ms <= 5500 && !a.finished(); ms += 20) {
                if (ms < 320 || failure == 7)
                    a.tick(ms, a.start, true, true, failure == 7 ? .8 : 1, true);
                else {
                    assert a.feed();
                    a.tick(failure == 1 ? 550 : ms, failure == 2 ? null : failure == 3 ?
                            pose(62,-15,180) : a.start, failure != 4, failure != 5,
                            failure == 6 ? Double.NaN : 1, true);
                }
            }
            aborted(a);
        }
        for (boolean reverse : new boolean[]{false, true}) {
            PreloadAuto a = new PreloadAuto(Alliance.BLUE, Plan.DOWN_PARK);
            a.start(true, 1);
            for (int ms=0; ms<12000; ms+=20)
                a.tick(ms, reverse && ms > 11100 ? pose(64,12,180) : a.start, true, true, 1, false);
            aborted(a);
        }
        for (boolean camera : new boolean[]{true, false}) {
            PreloadAuto a = new PreloadAuto(Alliance.RED, Plan.UP);
            a.start(true, 8);
            for (int ms = 0; ms <= 300; ms += 20) a.tick(ms, a.start, true, true, 1, true);
            assert a.feed();
            a.tick(320, a.start, true, true, camera ? 1 : .8, !camera);
            assert !a.feed() && a.pulses() == 1;
            for (int ms = 340; ms < 720; ms += 20) {
                a.tick(ms, a.start, true, true, 1, true);
                assert !a.feed();
            }
            a.tick(720, a.start, true, true, 1, true);
            assert a.loads() == 0;
            assert a.feed();
        }
        System.out.println("All four starts, wall theory, pulses, mirrored parking, park only and aborts passed");
    }
}
