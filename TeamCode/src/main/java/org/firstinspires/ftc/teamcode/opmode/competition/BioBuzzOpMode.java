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
        robot.telemetry.setShowObstacles(!(this instanceof BioBuzzTeleOp));
        robot.enableShotRecording(getClass().getSimpleName());
    }

    @Override public final void init_loop() {
        robot.updateSensors();
        if (this instanceof BioBuzzTeleOp) {
            robot.telemetry.addData("START", "Both flywheels spin if theory targets valid | Hold RB 1s to toggle");
            recoveryControls(true);
        }
        initializeFieldPose();
        robot.updateTelemetry("INIT");
    }

    @Override public final void loop() {
        robot.updateSensors();
        updateCommands();
        if (outputsEnabled()) robot.updateControls();
        robot.updateTelemetry(getClass().getSimpleName());
    }

    protected boolean outputsEnabled() { return true; }

    protected abstract void updateCommands();

    protected void initializeFieldPose() {
        // TeleOp keeps the live Pinpoint origin.
    }

    // Never poll the driver's recovery buttons during an active autonomous period.
    protected final void recoveryControls(boolean neutral) {
        robot.telemetry.addData("Stationary recovery", "Hold LB then X: saved | Y: reference");
        // Arm with LB alone so a buffered or held face button cannot rewrite the field pose.
        int buttons = (gamepad1.x ? 1 : 0) + (gamepad1.y ? 1 : 0);
        boolean ready = neutral && gamepad1.left_bumper;
        if (ready && recoveryArmed && buttons == 1) {
            if (gamepad1.x) robot.restoreSavedPose();
            else robot.useKnownReference();
        }
        recoveryArmed = ready && buttons == 0;
    }

    @Override public final void stop() {
        if (robot != null) robot.stop();
    }
}
