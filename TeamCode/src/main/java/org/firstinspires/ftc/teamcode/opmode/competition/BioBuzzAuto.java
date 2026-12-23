package org.firstinspires.ftc.teamcode.opmode.competition;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

abstract class BioBuzzAuto extends BioBuzzOpMode {
    private Pose2D startingPose;

    BioBuzzAuto(Alliance alliance) {
        this(alliance, null);
    }

    // Supply a measured field F start per routine; alliance alone does not define a start.
    BioBuzzAuto(Alliance alliance, Pose2D startingPose) {
        super(alliance);
        this.startingPose = startingPose;
    }

    @Override protected final void initializeFieldPose() {
        if (startingPose != null && robot.hasFieldPose()) {
            robot.setPos(startingPose);
            startingPose = null;
        }
    }

    @Override protected final void updateCommands() {
        // No validated route yet. Keep localization running without commanding motion.
        robot.drive.stop();
        robot.telemetry.addData("Auto", "Stationary - no route");
    }
}
