package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Collector {

    private DcMotorEx centerCollector;

    public Collector(HardwareMap hardwareMap) {
        centerCollector = hardwareMap.get(DcMotorEx.class, "centerCollector");
        centerCollector.setDirection(DcMotorSimple.Direction.REVERSE);
//        sideIntake = hardwareMap.get(CRServo.class, SIDE_INTAKE_NAME);
    }

    public void setCenterPower(double power) {
        centerCollector.setPower(power);
    }

    public double centerTicksPerSec() { return centerCollector.getVelocity(); }
    public double centerAmps() { return centerCollector.getCurrent(CurrentUnit.AMPS); }
}
