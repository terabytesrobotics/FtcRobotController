package org.firstinspires.ftc.teamcode.opmode.competition;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.Alliance;

public abstract class BioBuzzOpMode extends OpMode {
    private final Alliance alliance;
    protected Robot robot;
    private boolean recoveryArmed;

    protected BioBuzzOpMode(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override public final void init() {
        robot = new Robot(hardwareMap, telemetry, alliance);
    }

    @Override public final void init_loop() {
        robot.updateSensors();
        recoveryControls(true);
        robot.updateTelemetry("INIT");
    }

    @Override public final void loop() {
        robot.updateSensors();
        updateCommands();
        robot.updateControls();
        robot.updateTelemetry(getClass().getSimpleName());
    }

    protected abstract void updateCommands();

    // Never poll the driver's recovery buttons during an active autonomous period.
    protected final void recoveryControls(boolean neutral) {
        if (!robot.hasFieldPose()) {
            robot.telemetry.addData("Stationary only", "Hold LB then A: live | X: saved | Y: reference");
        }
        // Arm with LB alone so a buffered or held face button cannot rewrite the field pose.
        int buttons = (gamepad1.a ? 1 : 0) + (gamepad1.x ? 1 : 0) + (gamepad1.y ? 1 : 0);
        boolean ready = neutral && gamepad1.left_bumper;
        if (ready && recoveryArmed && buttons == 1) {
            if (gamepad1.a) robot.confirmLivePose();
            else if (gamepad1.x) robot.restoreSavedPose();
            else robot.useKnownReference();
        }
        recoveryArmed = ready && buttons == 0;
    }

    @Override public final void stop() {
        if (robot != null) robot.stop();
    }
}
