package org.firstinspires.ftc.teamcode.opmode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import org.firstinspires.ftc.teamcode.subsystem.PollenBar;

@TeleOp(name = "Pollen Bar Calibration", group = "Calibration")
public final class PollenBarCalibration extends OpMode {
    private static final int PORTS = 6;
    private final Servo[] positional = new Servo[PORTS];
    private final CRServo[] continuous = new CRServo[PORTS];
    private final Jog jog = new Jog();
    private int port;
    private boolean neutral;
    private String name;
    private PollenBar bar;
    private double position, up, down;
    private boolean commanded;
    private final Hold barHold = new Hold();
    private final Hold testHold = new Hold();
    private Hold selected;
    private String status = "No motion yet. Check linkage before first command.";

    @Override public void init() {
        bar = new PollenBar(hardwareMap);
        up = bar.up();
        down = bar.down();
        for (Servo s : hardwareMap.getAll(Servo.class))
            if (PollenBar.onControlHub(hardwareMap, s.getController())) positional[s.getPortNumber()] = s;
        for (CRServo s : hardwareMap.getAll(CRServo.class))
            if (PollenBar.onControlHub(hardwareMap, s.getController())) continuous[s.getPortNumber()] = s;
        select(1);
        report();
    }

    private void select(int next) {
        releaseTestPort();
        port = (next + PORTS) % PORTS;
        neutral = false;
        selected = bar.matches(positional[port]) ? barHold : testHold;
        commanded = selected.active();
        position = commanded ? selected.applied : (selected == barHold && PollenBar.valid(up) ? up : .5);
        name = continuous[port] != null ? hardwareMap.getNamesOf(continuous[port]) + " | CR servo"
                : positional[port] != null ? hardwareMap.getNamesOf(positional[port]) + " | Position servo"
                : "Unconfigured - disabled";
        status = "Release controls before testing";
    }

    @Override public void init_loop() { report(); }

    @Override public void start() {
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
        gamepad1.aWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.bWasPressed();
    }

    @Override public void loop() {
        int change = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        boolean apply = gamepad1.aWasPressed();
        boolean markUp = gamepad1.xWasPressed(), markDown = gamepad1.yWasPressed();
        boolean save = gamepad1.bWasPressed();
        if (change != 0) {
            select(port + change);
        } else if (!neutral) {
            neutral = !(gamepad1.left_bumper || gamepad1.right_bumper || gamepad1.dpad_left
                    || gamepad1.dpad_right || gamepad1.dpad_up || gamepad1.dpad_down
                    || gamepad1.a || gamepad1.b || gamepad1.x || gamepad1.y);
            if (neutral) status = "Ready - check physical clearance";
        } else if (continuous[port] != null) {
            double previous = jog.power;
            jog.update(System.nanoTime(), gamepad1.left_bumper, gamepad1.dpad_left, gamepad1.dpad_right);
            if (previous != jog.power) {
                continuous[port].setPower(jog.power);
                status = jog.power == 0 ? "Stopped | release D-pad to re-arm" : "Jogging";
            }
        } else if (positional[port] != null) {
            boolean calibrating = bar.matches(positional[port]);
            double limit = calibrating ? .5 : .03;
            position = Math.max(.5 - limit, Math.min(.5 + limit, position + step * .005));
            if (gamepad1.left_bumper && (apply || step != 0 && commanded)) {
                selected.apply(positional[port], position);
                commanded = true;
                status = "Command applied; check clearance";
            } else if (step != 0) {
                commanded = false;
                status = "Preview only | LB + A to apply";
            } else if (calibrating && commanded && markUp != markDown) {
                if (markUp) up = position;
                else down = position;
                status = "Marked " + (markUp ? "UP" : "DOWN") + " | not saved";
            } else if (calibrating && gamepad1.right_bumper && save) {
                status = bar.save(up, down) ? "Saved on Hub | restart TeleOp" : "Check both distinct marks / storage";
            }
        }
        report();
    }

    @Override public void stop() {
        releaseTestPort();
        barHold.release();
    }

    private void releaseTestPort() {
        testHold.release();
        if (jog.power != 0) continuous[port].setPower(0);
        jog.power = 0;
        jog.armed = true;
    }

    static final class Hold {
        private ServoControllerEx controller;
        private int port;
        private double applied = Double.NaN;
        private long nextPoll;
        private boolean enabled;

        boolean active() { return !Double.isNaN(applied); }

        void apply(Servo servo, double target) {
            port = servo.getPortNumber();
            servo.setPosition(target);
            applied = target;
            if (servo.getController() instanceof ServoControllerEx) {
                controller = (ServoControllerEx) servo.getController();
                controller.setServoPwmEnable(port);
                nextPoll = System.nanoTime();
            }
        }

        String pwm(long now) {
            if (controller == null) return "unknown";
            if (now - nextPoll >= 0) {
                enabled = controller.isServoPwmEnabled(port);
                nextPoll = now + 500_000_000L;
            }
            return enabled ? "enabled" : "OFF - check load and wiring";
        }

        void release() {
            if (controller != null) controller.setServoPwmDisable(port);
            controller = null;
            applied = Double.NaN;
        }
    }

    static final class Jog {
        private long started;
        private boolean armed = true;
        double power;

        void update(long now, boolean lb, boolean left, boolean right) {
            if (!left && !right) armed = true;
            else if (armed) {
                armed = false;
                if (lb && left != right) {
                    started = now;
                    power = right ? .12 : -.12;
                }
            }
            if (!lb || left == right || right != (power > 0) || now - started >= 200_000_000L)
                power = 0;
        }
    }

    private void report() {
        telemetry.addData("Control Hub port " + port, name);
        telemetry.addLine("D-pad up/down switches ports | release before test");
        if (barHold.active())
            telemetry.addData("Bar last applied / SDK PWM", "%.3f | %s", barHold.applied, barHold.pwm(System.nanoTime()));
        if (continuous[port] != null) {
            telemetry.addData("Power command", jog.power);
            telemetry.addLine("Hold LB, then left/right for up to 200 ms | release to stop");
        } else if (positional[port] != null) {
            telemetry.addData("Position", "%.3f | %s", position, commanded ? "sent" : "preview only");
            if (testHold.active())
                telemetry.addData("Test last applied / SDK PWM", "%.3f | %s", testHold.applied, testHold.pwm(System.nanoTime()));
            telemetry.addLine("Left/right preview 0.005 | LB + A apply | LB + left/right jog");
            if (bar.matches(positional[port])) {
                telemetry.addData("UP / DOWN", "%.3f / %.3f (-1 = unset)", up, down);
                telemetry.addLine("X mark UP | Y mark DOWN | RB + B save pair");
            } else telemetry.addLine("Identification only: 0.47-0.53 | no save");
        }
        telemetry.addLine(status);
    }
}
