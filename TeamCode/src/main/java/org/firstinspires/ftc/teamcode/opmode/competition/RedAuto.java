package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot.Alliance;

@Autonomous(name = "RED AUTO", group = "Competition", preselectTeleOp = "RED TELEOP")
public final class RedAuto extends BioBuzzAuto {
    public RedAuto() {
        super(Alliance.RED);
    }
}
