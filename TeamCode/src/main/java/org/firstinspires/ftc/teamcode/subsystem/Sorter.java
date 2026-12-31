package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class Sorter {
    public static volatile double NECTAR_TRANSPORT_DUTY = .50;
    private static final double NECTAR_FEED_DUTY = .30;
    private CRServo pollenKicker;
    private DcMotorEx nectarKicker;

    public Sorter(HardwareMap hardwareMap) {
        pollenKicker = hardwareMap.get(CRServo.class, "pollenKicker");
        nectarKicker = hardwareMap.get(DcMotorEx.class, "nectarKicker");
    }

    public void setPollenKickerPower(double power) {
        pollenKicker.setPower(power);
    }

    public void setNectarKickerPower(double power) {
        nectarKicker.setPower(power);
    }

    public static double nectarDuty(boolean transport, boolean feed) {
        if (!transport) return feed ? NECTAR_FEED_DUTY : 0;
        double duty = NECTAR_TRANSPORT_DUTY;
        return Double.isFinite(duty) ? Math.max(0, Math.min(1, duty)) : 0;
    }

    public double nectarTicksPerSec() { return nectarKicker.getVelocity(); }
    public double nectarAmps() { return nectarKicker.getCurrent(CurrentUnit.AMPS); }
}
