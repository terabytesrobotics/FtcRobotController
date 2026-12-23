package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot.Alliance;

@TeleOp(name = "RED TELEOP", group = "Competition")
public final class RedTeleOp extends BioBuzzTeleOp {
    public RedTeleOp() {
        super(Alliance.RED);
    }
}
