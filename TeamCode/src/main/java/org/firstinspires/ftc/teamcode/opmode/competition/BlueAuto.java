package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot.Alliance;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;

@Autonomous(name = "BLUE AUTO - UP", group = "Competition", preselectTeleOp = "BLUE TELEOP")
public final class BlueAuto extends BioBuzzAuto {
    public BlueAuto() {
        super(Alliance.BLUE, Plan.UP);
    }
}
