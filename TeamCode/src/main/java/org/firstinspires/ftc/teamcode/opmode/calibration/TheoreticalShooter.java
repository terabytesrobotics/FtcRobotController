package org.firstinspires.ftc.teamcode.opmode.calibration;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.SystemClock;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.WallStart;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import org.firstinspires.ftc.teamcode.opmode.ShooterControls;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Theoretical Shooter", group = "Calibration")
public final class TheoreticalShooter extends OpMode {
    private Robot robot;
    private WallStart wall;
    private final ShooterControls shooters = new ShooterControls();
    private boolean chooseReady, started;
    private static final String TAG = "TheoryGuard";
    private final TheoryGuard guard = new TheoryGuard();
    private Limelight3A camera;
    private ScheduledExecutorService monitor;
    private volatile boolean watching;
    private volatile String phase = "INIT";
    private volatile boolean registered;
    private boolean dryRun;
    private volatile WheelPowers powers = WheelPowers.ZERO;
    private long nextTrace;

    private final BroadcastReceiver usb = new BroadcastReceiver() {
        @Override public void onReceive(Context context, Intent intent) {
            if (!UsbManager.ACTION_USB_DEVICE_DETACHED.equals(intent.getAction())) return;
            UsbDevice d = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
            // This Hub enumerates the Limelight as a Linux USB Ethernet gadget.
            if (d != null && ("Limelight".equalsIgnoreCase(d.getManufacturerName())
                    || (d.getVendorId() == 0x1d6b && d.getProductId() == 0x0104))) {
                trip("LIMELIGHT_USB_DETACHED");
            }
        }
    };

    @Override public void init() {
        hardwareMap.appContext.registerReceiver(usb, new IntentFilter(UsbManager.ACTION_USB_DEVICE_DETACHED));
        registered = true;
    }

    @Override public void init_loop() {
        if (guard.fault() != null) return;
        if (robot == null) {
            telemetry.addLine("Rear at wall: D-pad left RED B1 | right BLUE E6");
            telemetry.addLine("Hold A while choosing for DRY RUN (outputs off)");
            telemetry.addLine("Hold both bumpers while choosing to KEEP existing field pose");
            boolean red = gamepad1.dpad_left, blue = gamepad1.dpad_right;
            if (!red && !blue) chooseReady = true;
            if (chooseReady && red != blue) {
                dryRun = gamepad1.a;
                robot = new Robot(hardwareMap, telemetry, red ? Robot.Alliance.RED : Robot.Alliance.BLUE);
                camera = hardwareMap.get(Limelight3A.class, "limelight");
                if (!dryRun) robot.enableShotRecording("TheoreticalShooter");
                if (!(gamepad1.left_bumper && gamepad1.right_bumper)) wall = new WallStart(robot.alliance);
            }
            return;
        }
        robot.updateSensors();
        if (wall != null) wall.seedOnce(robot.hasFieldPose(), robot::trySetPos);
        telemetry.addData("Alliance", robot.alliance);
        telemetry.addData("Check field pose", robot.hasFieldPose() ? robot.getPos() : robot.pinpointStatus());
        telemetry.addData("Outputs", dryRun ? "DRY RUN - INHIBITED" : "LIVE - BOTH wheels spin at START if valid");
        String link = linkFault();
        telemetry.addData("Guard", link == null ? "Links OK" : link);
        telemetry.addData("Start", ready() ? "Verify physical pose and release controls"
                : "Not ready: check Pinpoint, wall, driver and camera");
    }

    private boolean ready() {
        return guard.fault() == null && robot != null && gamepad1.getGamepadId() >= 0
                && linkFault() == null && robot.hasFieldPose() && (wall == null || wall.seeded() && wall.matches(
                robot.getPos().getX(DistanceUnit.INCH), robot.getPos().getY(DistanceUnit.INCH), robot.getHeadingDeg()));
    }

    @Override public void start() {
        if (!ready() || !gamepad1.atRest()) {
            String reason = camera == null ? "NO_ALLIANCE" : linkFault();
            trip(reason == null ? "START_NOT_READY_OR_INPUT_HELD" : reason);
            return;
        }
        guard.arm(SystemClock.elapsedRealtime(), gamepad1.getGamepadId(), gamepad1.getSequenceNumber());
        watching = true;
        monitor = Executors.newSingleThreadScheduledExecutor();
        monitor.scheduleWithFixedDelay(this::watch, 20, 20, TimeUnit.MILLISECONDS);
        RobotLog.ii(TAG, dryRun ? "START dry run" : "START live");
        shooters.start(gamepad1);
        started = true;
    }

    @Override public void loop() {
        if (!started) return;
        phase = "input";
        String reason = guard.sample(SystemClock.elapsedRealtime(), gamepad1.getGamepadId(),
                gamepad1.getSequenceNumber(), !gamepad1.atRest());
        if (reason == null) reason = linkFault();
        if (reason != null) trip(reason);
        if (dryRun && gamepad1.b) trip("DRY_RUN_SIMULATED_DETACH");
        if (halted()) return;
        phase = "pinpoint";
        robot.updateSensors();
        if (halted()) return;
        phase = "drive";
        DriveSignal drive = robot.fieldDriverSignal(gamepad1);
        if (!dryRun) powers = robot.driveRobotRelative(drive);
        phase = "aim";
        shooters.aim(robot, gamepad1);
        if (halted()) return;
        phase = "mechanisms";
        if (dryRun) {
            robot.telemetry.addData("DRY RUN", "Outputs inhibited | B simulates disconnect");
        } else {
            shooters.update(robot, gamepad1);
            robot.updateMechanisms();
            if (halted()) return;
            phase = "recording";
            robot.recordShots();
        }
        if (halted()) return;

        phase = "telemetry";
        shooters.report(robot);
        robot.updateTelemetry("Theoretical Shooter");
        phase = "between loops";
        halted();
    }

    private String linkFault() {
        return TheoryGuard.linkFault(NetworkConnectionHandler.getInstance().isPeerConnected(),
                camera.getTimeSinceLastUpdate());
    }

    // Only request SDK STOP from background callbacks. Motor writes stay on the OpMode thread.
    private void watch() {
        if (!watching || guard.fault() != null) return;
        try {
            long now = SystemClock.elapsedRealtime();
            String reason = guard.timingFault(now);
            if (reason == null) reason = linkFault();
            if (reason != null) trip(reason);
            else if (now >= nextTrace) {
                nextTrace = now + 100;
                RobotLog.ii(TAG, "sample " + trace(now));
            }
        } catch (RuntimeException failure) {
            trip("MONITOR_ERROR " + failure);
        }
    }

    private String trace(long now) {
        WheelPowers last = powers;
        return "ms=" + now + " stage=" + phase + guard.timing(now)
                + " lx=" + gamepad1.left_stick_x + " ly=" + gamepad1.left_stick_y
                + " rx=" + gamepad1.right_stick_x + " rt=" + gamepad1.right_trigger
                + " padTimestamp=" + gamepad1.timestamp
                + " lastDriveFL,FR,BL,BR=" + last.getFrontLeft() + "," + last.getFrontRight()
                + "," + last.getBackLeft() + "," + last.getBackRight()
                + " cameraAgeMs=" + (camera == null ? -1 : camera.getTimeSinceLastUpdate());
    }

    private synchronized void trip(String reason) {
        if (!registered) return;
        if (!guard.trip(reason)) {
            if ("LIMELIGHT_USB_DETACHED".equals(reason))
                RobotLog.ww(TAG, reason + " after " + guard.fault());
            return;
        }
        requestOpModeStop();
        RobotLog.ee(TAG, "STOP " + reason + " " + trace(SystemClock.elapsedRealtime()));
    }

    private boolean halted() {
        String reason = guard.timingFault(SystemClock.elapsedRealtime());
        if (reason != null) trip(reason);
        if (guard.fault() == null) return false;
        started = false;
        robot.stopOutputs();
        return true;
    }

    @Override public void stop() {
        watching = false;
        try {
            if (robot != null) robot.stop();
        } finally {
            if (monitor != null) monitor.shutdownNow();
            synchronized (this) {
                if (registered) hardwareMap.appContext.unregisterReceiver(usb);
                registered = false;
            }
            RobotLog.ii(TAG, "END " + (guard.fault() == null ? "SDK stop" : guard.fault()));
        }
    }
}
