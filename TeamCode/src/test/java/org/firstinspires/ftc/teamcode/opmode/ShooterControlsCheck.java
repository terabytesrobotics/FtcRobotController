package org.firstinspires.ftc.teamcode.opmode;

import org.firstinspires.ftc.teamcode.ShotTheory;
import org.firstinspires.ftc.teamcode.HiveAim;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystem.Sorter;

public final class ShooterControlsCheck {
    public static void main(String[] args) throws ReflectiveOperationException {
        ShooterControls match = ShooterControls.forMatch();
        match.start();
        // Hold from START, cross IDLE/FALLBACK, lose pose, recover, then toggle RB off.
        match.sample(false, 0, 1, 0, true, true);
        assert match.feeding() && match.spinning() && !match.collecting();
        match.sample(false, 0, 1, 1, true, false);
        assert match.feeding() && match.spinning();
        match.sample(false, 0, 1, 2, false, false);
        assert match.feeding() && !match.spinning();
        match.sample(true, 0, 1, 3, true, true);
        assert match.feeding() && match.spinning();
        match.sample(true, 0, 1, 1_000_000_003L, true, true);
        assert match.feeding() && !match.spinning();
        match.sample(false, 1, 1, 1_000_000_004L, true, true);
        assert match.feeding() && match.collecting();
        match.sample(false, 0, 0, 1_000_000_005L, false, false);
        assert !match.feeding() && match.transportingNectar();
        match.sample(false, 1, 1, 1_000_000_006L, false, false);
        assert match.feeding() && !match.collecting();
        match.sample(false, 0, 0, 1_000_000_007L, false, false);
        assert !match.feeding() && !match.transportingNectar();
        System.out.println("Match RT independent of speed, pose and RB; LT overlap and release passed");

        ShooterControls c = new ShooterControls();
        HiveAim aim = new HiveAim();
        java.lang.reflect.Method update = HiveAim.class.getDeclaredMethod("update", Pose2D.class, Robot.Alliance.class);
        update.setAccessible(true);
        ShotTheory pollen = new ShotTheory(true), nectar = new ShotTheory(false);
        c.start();
        for (int heading : new int[]{180, 105, 0, 180}) {
            update.invoke(aim, new Pose2D(DistanceUnit.INCH, 62, -12, AngleUnit.DEGREES, heading), Robot.Alliance.RED);
            pollen.update(aim);
            nectar.update(aim);
            if (heading == 0) assert !pollen.inTravel() && !nectar.inTravel();
            assert ShooterControls.canFeed(pollen, nectar);
            c.sample(false, 0, c.spinning() ? 1 : 0, 0, true, ShooterControls.canFeed(pollen, nectar));
            if (heading != 180) assert c.feeding();
        }
        nectar.driverSpeedFps(0);
        assert !ShooterControls.canFeed(pollen, nectar);
        c = new ShooterControls();
        assert !c.spinning();
        c.start();
        c.sample(true, 1, 1, 0, true, true);
        c.sample(true, 1, 1, 2_000_000_000L, true, true);
        assert c.spinning() && !c.feeding() && !c.collecting();
        c.sample(false, 0, 0, 3_000_000_000L, true, true);
        c.sample(true, .6, 1, 4_000_000_000L, true, true);
        c.sample(true, .9, 1, 4_999_999_999L, true, true);
        assert c.spinning() && c.collecting() && c.feeding();
        c.sample(true, .3, 1, 5_000_000_000L, true, true);
        c.sample(true, .7, 1, 7_000_000_000L, true, true);
        assert !c.spinning() && c.collecting() && !c.feeding();
        assert c.transportingNectar();
        c.sample(false, 0, 1, 8_000_000_000L, true, true);
        c.sample(true, 1, 1, 9_000_000_000L, true, true);
        c.sample(true, 1, 1, 10_000_000_000L, true, true);
        assert c.spinning() && !c.collecting() && !c.feeding();
        c.sample(false, 0, 0, 11_000_000_000L, true, true);
        c.sample(false, 0, 1, 12_000_000_000L, true, true);
        assert c.feeding();
        c.sample(false, 0, 1, 13_000_000_000L, true, false);
        assert c.spinning() && !c.feeding();
        c.sample(false, 0, 1, 14_000_000_000L, true, true);
        assert !c.feeding();
        c.sample(false, 0, 0, 15_000_000_000L, false, false);
        assert !c.spinning() && !c.feeding();
        c.sample(false, 0, 0, 16_000_000_000L, true, true);
        assert c.spinning() && !c.feeding();
        c.sample(true, 0, 0, 17_000_000_000L, false, false);
        c.sample(true, 0, 0, 18_000_000_000L, true, true);
        c.sample(false, 0, 0, 19_000_000_000L, true, true);
        assert !c.spinning() && !c.feeding();
        System.out.println("Flywheel hold, collector latch, feed release and invalidation passed");

        c.start();
        c.sample(false, 1, 1, 0, true, true);
        assert !c.transportingNectar() && !c.feeding();
        c.sample(false, 0, 0, 1, true, true);
        c.sample(false, 1, 0, 2, true, true);
        assert c.collecting() && c.transportingNectar() && !c.feeding();
        assert Sorter.nectarDuty(c.transportingNectar(), c.feeding()) == .50;
        c.sample(false, 0, 1, 3, true, true);
        assert c.transportingNectar() && c.feeding();
        assert Sorter.nectarDuty(c.transportingNectar(), c.feeding()) == .50;
        c.sample(false, 0, 0, 4, true, true);
        assert c.transportingNectar() && !c.feeding();
        c.sample(false, 0, 1, 5, true, false);
        assert c.transportingNectar() && !c.feeding() && c.spinning();
        assert Sorter.nectarDuty(c.transportingNectar(), c.feeding()) == .50;
        c.sample(false, 0, 1, 6, true, true);
        assert c.transportingNectar() && !c.feeding();
        c.sample(false, 0, 0, 7, true, true);
        c.sample(false, 1, 1, 8, true, true);
        assert !c.collecting() && !c.transportingNectar() && c.feeding();
        assert Sorter.nectarDuty(c.transportingNectar(), c.feeding()) == .30;
        Sorter.NECTAR_TRANSPORT_DUTY = .57;
        assert Sorter.nectarDuty(true, false) == .57 && Sorter.nectarDuty(false, true) == .30;
        Sorter.NECTAR_TRANSPORT_DUTY = Double.NaN;
        assert Sorter.nectarDuty(true, true) == 0;
        Sorter.NECTAR_TRANSPORT_DUTY = .50;
        c.sample(false, 0, 0, 9, true, true);
        assert !c.transportingNectar() && !c.feeding();
        c.sample(false, 1, 0, 10, false, true);
        assert c.collecting() && c.transportingNectar() && !c.feeding();
        System.out.println("LT Nectar transport, RT overlap, independent releases and theory gates passed");
        for (int run = 0; run < 2; run++) {
            c.start();
            ShotTheory p = new ShotTheory(true), n = new ShotTheory(false);
            c.adjust(p, n, false, false, 1, false);
            c.adjust(p, n, true, true, 0, false); // LB+X recovery must not select Nectar.
            c.adjust(p, n, false, false, 1, false);
            c.adjust(p, n, true, false, -1, false);
            assert p.offsetFps() == 1 && n.offsetFps() == -.5;
            c.adjust(p, n, false, false, 0, true);
            assert n.offsetFps() == 0 && p.offsetFps() == 1;
        }
        System.out.println("Wheel-specific trims, reset and LB recovery passed");
    }
}
