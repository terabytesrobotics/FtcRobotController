package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.google.gson.Gson;
import com.google.gson.JsonObject;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.WallStart;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.util.data.Node;
import java.util.Arrays;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;

// Host test of Dashboard 0.6.0 canvas operations; no Hub or browser required.
public final class OverlayCheck {
    public static void main(String[] args) throws Exception {
        check(Robot.Alliance.RED, true, 36, 134);
        check(Robot.Alliance.BLUE, true, 108, 10);
        check(Robot.Alliance.RED, false, 0, 0);
        checkMatch(false);
        checkMatch(true);
        System.out.println("OverlayCheck passed");
    }

    private static DashboardTelemetryWrapper dashboard() {
        Telemetry stub = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, method, args) -> null);
        return new DashboardTelemetryWrapper(stub, stub);
    }

    private static TelemetryPacket packet(DashboardTelemetryWrapper dashboard) throws Exception {
        Field packet = DashboardTelemetryWrapper.class.getDeclaredField("packet");
        packet.setAccessible(true);
        return (TelemetryPacket) packet.get(dashboard);
    }

    private static void checkMatch(boolean showObstacles) throws Exception {
        DashboardTelemetryWrapper dashboard = dashboard();
        dashboard.setShowObstacles(showObstacles);
        double x = 48.2 * Constants.IN_TO_MM, y = 17 * Constants.IN_TO_MM;
        dashboard.draw(x, y, Math.toRadians(154.3), 100);
        dashboard.drawPath(Arrays.asList(new Node(x, y), new Node(0, 0)));
        Gson gson = new Gson();
        int lines = 0, images = 0, circles = 0;
        double rotation = 0;
        for (Object op : packet(dashboard).fieldOverlay().getOperations()) {
            JsonObject data = gson.toJsonTree(op).getAsJsonObject();
            if (data.has("path")) {
                assert rotation == 0 && data.get("usePageFrame").getAsBoolean();
                images++;
            }
            if (data.has("rotation")) rotation = data.get("rotation").getAsDouble();
            if (data.has("radius")) {
                assert rotation == Math.PI;
                circles++;
            }
            if (!data.has("xPoints")) continue;
            assert rotation == Math.PI;
            double[] xs = gson.fromJson(data.get("xPoints"), double[].class);
            double[] ys = gson.fromJson(data.get("yPoints"), double[].class);
            assert Math.abs(xs[0] - 48.2) < .001 && Math.abs(ys[0] - 17) < .001;
            if (lines++ == 0) assert xs[1] < xs[0] && ys[1] > ys[0]; // points up-right
            else assert xs[1] == 0 && ys[1] == 0;
        }
        assert images == 1 && lines == 2 && rotation == 0;
        assert showObstacles ? circles > 1 : circles == 1;
    }

    private static void check(Robot.Alliance alliance, boolean ready, int pageX, int pageY) throws Exception {
        DashboardTelemetryWrapper dashboard = dashboard();
        WallStart wall = new WallStart(alliance);
        Pose2D stage = new Pose2D(DistanceUnit.INCH, wall.stageXIn, wall.yIn, AngleUnit.DEGREES, wall.headingDeg);
        dashboard.drawLocalization(ready ? wall.pose() : null, stage, "INIT", ready ? "READY" : "Lost", DriveSignal.ZERO);
        TelemetryPacket frame = packet(dashboard);
        Gson gson = new Gson();
        int lines = 0, images = 0;
        double rotation = 0;
        for (Object op : frame.fieldOverlay().getOperations()) {
            JsonObject data = gson.toJsonTree(op).getAsJsonObject();
            if (data.has("path")) {
                images++;
                assert data.get("usePageFrame").getAsBoolean();
                assert data.get("x").getAsDouble() == 0 && data.get("y").getAsDouble() == 0;
                assert data.get("width").getAsDouble() == 144 && data.get("height").getAsDouble() == 144;
            }
            if (data.has("rotation")) rotation = data.get("rotation").getAsDouble();
            if (!data.has("xPoints")) continue;
            assert rotation == Math.PI;
            double[] xs = gson.fromJson(data.get("xPoints"), double[].class);
            double[] ys = gson.fromJson(data.get("yPoints"), double[].class);
            // Renderer rotates pi/2 and flips vertical; extra pi puts +X down, +Y right.
            assert Math.abs(xs[0] - (lines == 0 ? wall.stageXIn : wall.xIn)) < .001;
            assert Math.abs(ys[0] - wall.yIn) < .001 && Math.abs(ys[1] - ys[0]) < .001;
            assert Math.abs(xs[1]) < Math.abs(xs[0]);
            if (++lines == 2) {
                assert Math.abs(72 + ys[0] - pageX) < .001;
                assert Math.abs(72 + xs[0] - pageY) < .001;
            }
        }
        assert images == 1 && lines == (ready ? 2 : 1) && rotation == 0;
    }
}
