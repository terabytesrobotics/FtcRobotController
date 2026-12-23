package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot.Alliance;

@TeleOp(name = "BLUE TELEOP", group = "Competition")
public final class BlueTeleOp extends BioBuzzTeleOp {
    public BlueTeleOp() {
        super(Alliance.BLUE);
    }
}
