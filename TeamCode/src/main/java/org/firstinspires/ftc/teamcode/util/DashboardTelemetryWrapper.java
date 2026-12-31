package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.element.StaticGameElementMappings;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.util.data.Node;

import java.util.List;

public class DashboardTelemetryWrapper extends MultipleTelemetry {
    private TelemetryPacket packet = new TelemetryPacket();
    private boolean showObstacles = true;
    private static final double ROBOT_RADIUS_INCHES = 9.0;
    private static final String FIELD_IMAGE = "biobuzz-field.png";

    public DashboardTelemetryWrapper(Telemetry telemetry, Telemetry dashboardTelemetry) {
        super(telemetry, dashboardTelemetry);
    }

    @Override
    public Item addData(String s, Object o) {
        packet.put(s, o);
        return super.addData(s, o);
    }

    // Both OpModes compare measured and commanded gearbox-output RPM before the chain.
    public void reportShooterSpeed(String label, Turret turret, double targetRpm,
                                   double currentRpm, double commandedPower) {
        double speedRatio = targetRpm > 0.0 ? currentRpm / targetRpm : 0.0;
        addData(label + "Graph: velocity / setpoint (0-1)", Range.clip(speedRatio, 0.0, 1.0));
        addData(label + "Graph: motor duty command (0-1)", commandedPower);
        addData(label + "Velocity / setpoint (unclipped)", speedRatio);
        addData(label + "Flywheel surface target (ft/s)", turret.flywheelSurfaceFeetPerSecond(targetRpm));
        addData(label + "Flywheel surface estimate (ft/s)", turret.flywheelSurfaceFeetPerSecond(currentRpm));
    }

    public void setShowObstacles(boolean show) {
        showObstacles = show;
    }

    private Canvas fieldVectors() {
        // Dashboard vectors default to +X up, +Y left. BIOBUZZ has +X down, +Y right.
        return packet.fieldOverlay().setRotation(Math.PI);
    }

    private Canvas fieldBackground() {
        Canvas field = packet.fieldOverlay();
        field.drawImage(FIELD_IMAGE, 0.0, 0.0, 144.0, 144.0);
        return fieldVectors();
    }

    // Auto Collect: no path search or obstacle sampling. Both poses are in F.
    public void drawLocalization(Pose2D live, Pose2D waypoint, String phase, String status, DriveSignal drive) {
        Canvas field = fieldBackground();
        packet.put("Auto Collect", phase);
        packet.put("Pinpoint / Status", status);
        packet.put("Drive / Forward", drive.getForward());
        packet.put("Drive / Left", drive.getLeft());
        packet.put("Drive / CCW", drive.getCounterclockwise());
        if (waypoint != null) {
            field.setStrokeWidth(1);
            markPose(field, "Waypoint (orange)", waypoint, 5, "#FF8800");
        }
        if (live != null) {
            field.setStrokeWidth(2);
            markPose(field, "Pinpoint (blue)", live, ROBOT_RADIUS_INCHES, "#0077EE");
        }
        field.setRotation(0);
        field.setStrokeWidth(1);
    }

    private void markPose(Canvas field, String label, Pose2D pose, double radius, String color) {
        double x = pose.getX(DistanceUnit.INCH), y = pose.getY(DistanceUnit.INCH);
        packet.put(label + " / X (in)", x);
        packet.put(label + " / Y (in)", y);
        packet.put(label + " / Heading (deg)", pose.getHeading(AngleUnit.DEGREES));
        drawPose(field, x, y, pose.getHeading(AngleUnit.RADIANS), radius, color);
    }

    public void draw(double currentX, double currentY, double currentHeading, double cellSize) {
        Canvas field = fieldBackground();
        if (showObstacles) drawObstacles(cellSize);

        drawPose(field, currentX / Constants.IN_TO_MM, currentY / Constants.IN_TO_MM,
                currentHeading, ROBOT_RADIUS_INCHES, "#2196F3");
        field.setRotation(0);
    }

    private void drawPose(Canvas field, double x, double y,
                          double heading, double radius, String color) {
        field.setStroke(color);
        field.strokeCircle(x, y, radius);

        field.strokeLine(x, y, x + radius * Math.cos(heading), y + radius * Math.sin(heading));
    }

    public void drawPath(List<Node> path) {
        if (path == null || path.size() < 2) return;

        Canvas field = fieldVectors();
        field.setStroke("#FF9800");

        for (int i = 0; i < path.size() - 1; i++) {
            Node a = path.get(i);
            Node b = path.get(i + 1);

            field.strokeLine(
                    a.x / Constants.IN_TO_MM,
                    a.y / Constants.IN_TO_MM,
                    b.x / Constants.IN_TO_MM,
                    b.y / Constants.IN_TO_MM
            );
        }
        field.setRotation(0);
    }

    public void updateDashboard() {
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
        packet = new TelemetryPacket();
    }

    public void drawObstacles(double cellSamplingMM) {
        Canvas field = packet.fieldOverlay();

        field.setStroke("#F44336");
        field.setFill("#F44336");

        for (Node obstacle : StaticGameElementMappings.obstacleNodes(cellSamplingMM)) {
            double x = obstacle.x / Constants.IN_TO_MM;
            double y = obstacle.y / Constants.IN_TO_MM;

            double radius = cellSamplingMM / Constants.IN_TO_MM / 2.0;

            field.fillCircle(x, y, radius);
        }
    }
}
