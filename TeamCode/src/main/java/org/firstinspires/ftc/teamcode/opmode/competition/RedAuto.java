package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;

@Autonomous(name = "RED AUTO - UP", group = "Competition", preselectTeleOp = "RED TELEOP")
public final class RedAuto extends BioBuzzAuto {
    public RedAuto() {
        super(Alliance.RED, Plan.UP);
    }
}
