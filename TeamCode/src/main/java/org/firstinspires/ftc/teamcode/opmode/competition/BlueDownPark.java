package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

@Autonomous(name = "BLUE AUTO - DOWN + PARK", group = "Competition", preselectTeleOp = "BLUE TELEOP")
public final class BlueDownPark extends BioBuzzAuto {
    public BlueDownPark() {
        super(Alliance.BLUE, Plan.DOWN_PARK);
    }
}
