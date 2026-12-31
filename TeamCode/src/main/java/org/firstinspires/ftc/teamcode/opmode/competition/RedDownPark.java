package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.PreloadAuto.Plan;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

@Autonomous(name = "RED AUTO - DOWN + PARK", group = "Competition", preselectTeleOp = "RED TELEOP")
public final class RedDownPark extends BioBuzzAuto {
    public RedDownPark() {
        super(Alliance.RED, Plan.DOWN_PARK);
    }
}
