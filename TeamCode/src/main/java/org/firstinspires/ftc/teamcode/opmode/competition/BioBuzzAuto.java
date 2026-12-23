package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.teamcode.Robot.Alliance;

abstract class BioBuzzAuto extends BioBuzzOpMode {
    BioBuzzAuto(Alliance alliance) {
        super(alliance);
    }

    @Override protected final void updateCommands() {
        // No validated route yet. Keep localization running without commanding motion.
        robot.drive.stop();
        robot.telemetry.addData("Auto", "Stationary - no route");
    }
}
