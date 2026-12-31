package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.drive.DriveSignal;
import org.firstinspires.ftc.teamcode.drive.MecanumMixer;
import org.firstinspires.ftc.teamcode.drive.WheelPowers;
import org.firstinspires.ftc.teamcode.element.StaticGameElementMappings;
import org.firstinspires.ftc.teamcode.subsystem.Collector;
import org.firstinspires.ftc.teamcode.subsystem.Drive;
import org.firstinspires.ftc.teamcode.subsystem.NectarVelocity;
import org.firstinspires.ftc.teamcode.subsystem.PollenVelocity;
import org.firstinspires.ftc.teamcode.subsystem.ShooterCalibration;
import org.firstinspires.ftc.teamcode.subsystem.Sorter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.training.Shot;
import org.firstinspires.ftc.teamcode.training.ShotCurve;
import org.firstinspires.ftc.teamcode.training.ShotLog;
import org.firstinspires.ftc.teamcode.training.MatchRecording;
import org.firstinspires.ftc.teamcode.util.AStarPathfinder;
import org.firstinspires.ftc.teamcode.util.DashboardTelemetryWrapper;
import org.firstinspires.ftc.teamcode.vision.HivePreview;
import org.firstinspires.ftc.teamcode.util.MathHelper;
import org.firstinspires.ftc.teamcode.util.PIDController;
import org.firstinspires.ftc.teamcode.util.data.Node;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Locale;

// https://github.com/FIRST-Tech-Challenge/FtcRobotController/blob/master/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/SensorLimelight3A.java
public class Robot {
    public enum Alliance { RED, BLUE }
    public final Alliance alliance;
    private final MatchPose matchPose;
    private GoBildaPinpointDriver pinpoint;
    private Pose2D livePose;
    private boolean controlsStarted;
    private String pinpointStatus = "Waiting";
    private static final double POLLEN_KICKER_DUTY = .70;
    public static final double COLLECTOR_DUTY = .65;
    static final double MATCH_DEFAULT_FPS = 41, MATCH_STEP_FPS = .5;
    static final double MATCH_MIN_FPS = 38, MATCH_MAX_FPS = 50;
    private double matchSpeedFps = MATCH_DEFAULT_FPS;
    private double collectorDuty, pollenKickerDuty, nectarKickerDuty;
    private final HiveAim hiveAim = new HiveAim();
    public final ShotTheory pollenTheory = new ShotTheory(true);
    public final ShotTheory nectarTheory = new ShotTheory(false);
    private boolean currentAim;
    private String curveWarning;
    private boolean feedRequested, nectarTransport, driverFeed;
    private MatchRecording recording;
    private HivePreview hivePreview;
    private DriveSignal recordedDrive = DriveSignal.ZERO;
    private WheelPowers recordedPowers = WheelPowers.ZERO;
    private VoltageSensor battery;
    public Drive drive;
    public Collector collector;
    public Turret pollenTurret;
    public Turret nectarTurret;
    public Sorter sorter;
    public AprilTagProcessor aprilTagProcessor;
    public AprilTagLibrary aprilTagLib;
    private VisionPortal visionPortal;
    public HardwareMap hardwareMap;
    public final DashboardTelemetryWrapper telemetry;
    private final int moveToThreshold = 5;
    private final double rotateToThreshold = Math.PI / 32.0;
    private final double minPunchApplication = 0.05;
    private final double maxPunchApplication = 0.2;
    private final double punch = 0.2;
    public final double kP_POWER_PER_MM = 0.006;
//    public final double kI_POWER_PER_MM_SEC = 20.0;
    public final double kI_POWER_PER_MM_SEC = 0.0;
    public final double kD_POWER_PER_MM_PER_SEC = 0.0007;
    public final PIDController xDriveController = new PIDController(kP_POWER_PER_MM, 1E-5 * kI_POWER_PER_MM_SEC, kD_POWER_PER_MM_PER_SEC);
    public final PIDController yDriveController = new PIDController(kP_POWER_PER_MM, 1E-5 * kI_POWER_PER_MM_SEC, kD_POWER_PER_MM_PER_SEC);
    public final PIDController rDriveController = new PIDController(5.4, 0, .21);
    Limelight3A limelight;
    private double maxTranslationPower = 0.7;
    private double maxRotationPower = 0.60;
    private final ElapsedTime updateTimer = new ElapsedTime();
    public double updateDTSeconds = 0;

//    private double cellSamplingMM = 30;
//    private AStarPathfinder drivePathfinder = new AStarPathfinder(20 * Constants.IN_TO_MM, 22 * Constants.IN_TO_MM, cellSamplingMM, StaticGameElementMappings.obstacleNodes(cellSamplingMM));
    private double cellSamplingMM = 100;
    private AStarPathfinder drivePathfinder = new AStarPathfinder(1, 1, cellSamplingMM, StaticGameElementMappings.obstacleNodes(cellSamplingMM));
    private Node lastPathfindGoal;
    private List<Node> lastAStarPath;
    private int pathIndex;

    /** Legacy modes expect a reset origin. Competition modes must supply an alliance. */
    @Deprecated
    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, null);
    }

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance) {
        this.alliance = alliance;
        matchPose = alliance == null ? null : new MatchPose(
                hardwareMap.appContext.getSharedPreferences("biobuzz-localization", 0), alliance.name());
        drive = new Drive(hardwareMap);
        collector = new Collector(hardwareMap);
        // Gearbox-output RPM, ticks per gearbox-output revolution, flywheel overdrive.
        pollenTurret = new Turret(hardwareMap, "pollenRot", "pollenShooter",
                6000.0, 28.0, 10.0 / 10.0);
        nectarTurret = new Turret(hardwareMap, "nectarRot", "nectarShooter",
                6000.0, 28.0, 10.0 / 10.0);
        nectarTurret.setShooterDirection(DcMotorSimple.Direction.REVERSE);
        sorter = new Sorter(hardwareMap);
        if (matchPose != null) {
            SharedPreferences saved = hardwareMap.appContext.getSharedPreferences(ShooterCalibration.STORE, 0);
            pollenTurret.configureVelocity(new PollenVelocity(
                    ShooterCalibration.decode(saved.getString(ShooterCalibration.POLLEN, null)), this::batteryVolts));
            nectarTurret.configureVelocity(new NectarVelocity(
                    ShooterCalibration.decode(saved.getString(ShooterCalibration.NECTAR, null))));
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                battery = sensor;
                break;
            }
            stopOutputs();
        }
        if (matchPose == null) {
            configurePinpoint(hardwareMap);
            pinpoint.resetPosAndIMU();
            try {
                Thread.sleep(500);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0));
        } else {
            try {
                configurePinpoint(hardwareMap);
            } catch (RuntimeException fault) {
                pinpoint = null;
                pinpointStatus = fault.toString();
            }
        }

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();

        this.hardwareMap = hardwareMap;
        this.telemetry = new DashboardTelemetryWrapper(telemetry, FtcDashboard.getInstance().getTelemetry());
        this.telemetry.setMsTransmissionInterval(50);
    }

    public void loadShotCurves() {
        try {
            ShotLog log = new ShotLog(ShotLog.file());
            if (log.unreadable() != 0) {
                curveWarning = "Unreadable shot data; manual RPM";
                return;
            }
            ShotCurve pollen = log.fit(Shot.Wheel.POLLEN);
            ShotCurve nectar = log.fit(Shot.Wheel.NECTAR);
            pollenTurret.useShotCurve(pollen);
            nectarTurret.useShotCurve(nectar);
        } catch (java.io.IOException | RuntimeException error) {
            curveWarning = "Manual RPM: " + error;
        }
    }

    private void configurePinpoint(HardwareMap map) {
        pinpoint = map.get(GoBildaPinpointDriver.class, "pinpoint");
        final double forwardPodLeftIn = 5.5;
        final double strafePodForwardIn = 4.25;
        pinpoint.setOffsets(forwardPodLeftIn, strafePodForwardIn, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
    }

    /** Legacy modes flush telemetry before their loop. */
    @Deprecated
    public void update() {
        pinpoint.update();
        telemetry.update();
        updateDTSeconds = updateTimer.seconds();
        updateTimer.reset();
    }

    public void updateSensors() {
        currentAim = false;
        voltageRead = false;
        updateDTSeconds = updateTimer.seconds();
        updateTimer.reset();
        livePose = null;
        if (pinpoint == null) return;
        try {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            pinpointStatus = status.name();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                Pose2D pose = pinpoint.getPosition();
                if (MatchPose.finite(pose)) livePose = pose;
                else pinpointStatus = "Non-finite pose";
            }
        } catch (RuntimeException fault) {
            pinpointStatus = fault.toString();
        }
        if (livePose == null) matchPose.resetDelta();
        else matchPose.observe(livePose, System.currentTimeMillis(), updateDTSeconds);
    }

    public boolean hasFieldPose() {
        return livePose != null;
    }

    public String pinpointStatus() { return pinpointStatus; }

    // Both encoder registers are in the SDK's default Pinpoint bulk update.
    public int podXTicks() { return pinpoint.getEncoderX(); }
    public int podYTicks() { return pinpoint.getEncoderY(); }

    public void restoreSavedPose() {
        Pose2D pose = matchPose.candidate(System.currentTimeMillis());
        if (pose != null) setPos(pose);
    }

    public void useKnownReference() {
        Pose2D pose = matchPose.reference();
        if (pose != null) setPos(pose);
    }

    public boolean initializeAutoPose(Pose2D start) {
        telemetry.addData("Auto start", matchPose.initializeAuto(start, livePose, this::trySetPos));
        return matchPose.autoReady(start, livePose);
    }

    public void collect(double duty) {
        collectorDuty = Range.clip(duty, 0, 1);
    }

    public void aimAtAllianceHive() {
        aimAtAllianceHive(0);
    }

    public void aimAtAllianceHive(double trimDeg) {
        if (!hasFieldPose()) {
            pollenTurret.selectShotSpeed(Double.NaN, Double.NaN);
            nectarTurret.selectShotSpeed(Double.NaN, Double.NaN);
            telemetry.addData("Hive / Cell", "No pose - holding angles");
            return;
        }
        hiveAim.update(livePose, alliance);
        currentAim = true;
        target(pollenTurret, true, hiveAim.pollenDegrees(), trimDeg);
        target(nectarTurret, false, hiveAim.nectarDegrees(), trimDeg);
        telemetry.addData("Hive / Cell", alliance + " " + hiveAim.side());
    }

    private void target(Turret turret, boolean pollen, double bearing, double trimDeg) {
        turret.setHeadingDegrees(bearing + trimDeg);
        double range = hiveAim.rangeIn(pollen);
        turret.selectShotSpeed(range, turret.getHeadingTargetDegrees() - bearing);
        telemetry.addData((pollen ? "Pollen" : "Nectar") + " / Range (in)", range);
    }

    public HiveAim hiveAim() { return hiveAim; }
    public boolean currentAim() { return currentAim; }

    public void aimWithTheory() {
        aimWithTheory(false);
    }

    public void aimWithTheory(boolean driver) {
        aimAtAllianceHive();
        HiveAim aim = hasFieldPose() ? hiveAim : null;
        pollenTheory.update(aim);
        nectarTheory.update(aim);
        double x = hasFieldPose() ? livePose.getX(DistanceUnit.INCH) : Double.NaN;
        pollenTurret.setSurfaceSpeed(driver ? pollenTheory.driverSpeedFps(x) : pollenTheory.targetFps(),
                pollenTheory.mode() == ShotTheory.Mode.THEORY);
        nectarTurret.setSurfaceSpeed(driver ? nectarTheory.driverSpeedFps(x) : nectarTheory.targetFps(),
                nectarTheory.mode() == ShotTheory.Mode.THEORY);
    }

    private double lastVolts = Double.NaN;
    private long voltageNanos;
    private boolean voltageRead;

    // One Hub transaction per sensor loop, shared by pollen control, telemetry and shot capture.
    public double batteryVolts() {
        if (voltageRead) return lastVolts;
        voltageRead = true;
        try {
            lastVolts = battery == null ? Double.NaN : battery.getVoltage();
            if (!Double.isFinite(lastVolts) || lastVolts <= 0) lastVolts = Double.NaN;
        } catch (RuntimeException unavailable) {
            lastVolts = Double.NaN;
        }
        voltageNanos = System.nanoTime();
        return lastVolts;
    }

    public double lastBatteryVolts() { return lastVolts; }
    public long voltageNanos() { return voltageNanos; }

    public double kickerDuty(boolean pollen) { return pollen ? pollenKickerDuty : nectarKickerDuty; }

    public void setShootersEnabled(boolean enabled) {
        pollenTurret.setEnabled(enabled);
        nectarTurret.setEnabled(enabled);
    }

    static double nextMatchSpeedFps(double currentFps, int steps) {
        return Math.max(MATCH_MIN_FPS, Math.min(MATCH_MAX_FPS, currentFps + steps * MATCH_STEP_FPS));
    }

    // Shared wheel-surface target, independent gearing, calibrations and feedback.
    public void adjustShooterSpeed(int steps) {
        matchSpeedFps = nextMatchSpeedFps(matchSpeedFps, steps);
        pollenTurret.setManualSurfaceSpeed(matchSpeedFps);
        nectarTurret.setManualSurfaceSpeed(matchSpeedFps);
    }

    public double matchSpeedFps() { return matchSpeedFps; }

    public void feedShooters(boolean requested) {
        feedShooters(requested, false);
    }

    // Nectar transport is independent of the Nectar flywheel.
    public void feedShooters(boolean requested, boolean transportNectar) {
        driverFeed = false;
        feedRequested = requested;
        nectarTransport = transportNectar;
    }

    // Match RT runs both kickers independently of flywheel enable or target speed.
    public void driverKickers(boolean both, boolean transportNectar) {
        feedRequested = false;
        driverFeed = both;
        nectarTransport = transportNectar;
    }

    public void enableShotRecording(String mode) {
        recording = new MatchRecording(mode);
    }

    public void recordGates(String state, String feed, CellGate cell) {
        if (recording != null) recording.gates(state, feed, cell);
    }

    public void recordShots() {
        if (recording != null)
            recording.sample(this, recordedDrive, recordedPowers, collectorDuty, pollenTheory, nectarTheory);
    }

    public void updateControls() {
        controlsStarted = true;
        matchPose.checkpoint(livePose, System.currentTimeMillis(), false);
        updateMechanisms(driverFeed);
        recordShots();
    }

    // Training exercises the same mechanisms without checkpointing a practice pose for a match.
    public void updateMechanisms() {
        updateMechanisms(false);
    }

    // Match RT and manual Shot Lab can transport pieces even with both flywheels off.
    public void updateMechanisms(boolean runBothKickers) {
        pollenTurret.updateControls(updateDTSeconds);
        nectarTurret.updateControls(updateDTSeconds);
        pollenKickerDuty = (runBothKickers || (feedRequested && pollenTurret.isEnabled())) ? POLLEN_KICKER_DUTY : 0;
        nectarKickerDuty = Sorter.nectarDuty(nectarTransport,
                runBothKickers || (feedRequested && nectarTurret.isEnabled()));
        sorter.setPollenKickerPower(pollenKickerDuty);
        sorter.setNectarKickerPower(nectarKickerDuty);
        collector.setCenterPower(collectorDuty);
    }

    // Training can interlock all powered outputs without ending localization or the camera session.
    public void stopOutputs() {
        drive.stop();
        pollenTurret.stop();
        nectarTurret.stop();
        driverFeed = feedRequested = nectarTransport = false;
        collectorDuty = pollenKickerDuty = nectarKickerDuty = 0;
        sorter.setPollenKickerPower(0);
        sorter.setNectarKickerPower(0);
        collector.setCenterPower(0);
    }

    public void stop() {
        try {
            stopOutputs();
            if (controlsStarted) matchPose.checkpoint(livePose, System.currentTimeMillis(), true);
            limelight.stop();
        } finally {
            if (hivePreview != null) hivePreview.stop();
            if (recording != null) recording.close();
        }
    }

    public void updateTelemetry(String mode) {
        if (curveWarning != null) telemetry.addData("Shot model", curveWarning);
        telemetry.addData("Mode", alliance + " " + mode);
        telemetry.addData("Localization", hasFieldPose() ? "Live Pinpoint" : "No current reading");
        telemetry.addData("Pinpoint", pinpointStatus);
        if (livePose != null) {
            telemetry.addData("Live field estimate", String.format(Locale.US, "%.1f, %.1f in, %.1f deg",
                    livePose.getX(DistanceUnit.INCH), livePose.getY(DistanceUnit.INCH),
                    livePose.getHeading(AngleUnit.DEGREES)));
        }
        matchPose.report(telemetry, System.currentTimeMillis());
        telemetry.addData("Field reference", matchPose.reference() == null
                ? "Not configured" : MatchPose.REFERENCE_ALLIANCE_X_IN_Y_IN_DEG);
        telemetry.addData("Loop (ms)", updateDTSeconds * 1000);
        if (Double.isFinite(batteryVolts())) telemetry.addData("Battery / Voltage (V)", lastVolts);
        else telemetry.addData("Battery / Voltage", "Unavailable - no compensation");
        pollenTurret.report(telemetry, "Pollen / ");
        nectarTurret.report(telemetry, "Nectar / ");
        telemetry.addData("Graph: 100% speed reference", 1.0);
        telemetry.addData("Collector / Duty command (0-1)", collectorDuty);
        telemetry.addData("Pollen / Kicker duty command (0-1)", pollenKickerDuty);
        telemetry.addData("Nectar / Kicker duty command (0-1)", nectarKickerDuty);
        telemetry.update();
        updateDashboard();
    }

    public void updateDashboard() {
        if (matchPose == null || hasFieldPose()) {
            telemetry.draw(getX(), getY(), getHeadingRad(), cellSamplingMM);
            telemetry.drawPath(lastAStarPath);
        }
        telemetry.updateDashboard();
    }

    public Pose2D getPos() {
        return matchPose == null ? pinpoint.getPosition() : livePose;
    }

    public double getX() {
        if (matchPose == null) return pinpoint.getPosX(DistanceUnit.MM);
        return hasFieldPose() ? livePose.getX(DistanceUnit.MM) : Double.NaN;
    }

    public double getY() {
        if (matchPose == null) return pinpoint.getPosY(DistanceUnit.MM);
        return hasFieldPose() ? livePose.getY(DistanceUnit.MM) : Double.NaN;
    }

    public double getHeadingDeg() {
        if (matchPose == null) return pinpoint.getHeading(AngleUnit.DEGREES);
        return hasFieldPose() ? livePose.getHeading(AngleUnit.DEGREES) : Double.NaN;
    }

    public double getHeadingRad() {
        if (matchPose == null) return pinpoint.getHeading(AngleUnit.RADIANS);
        return hasFieldPose() ? livePose.getHeading(AngleUnit.RADIANS) : Double.NaN;
    }

    public void setPos(Pose2D pose) {
        trySetPos(pose);
    }

    // A successful write still requires a fresh Pinpoint readback.
    public boolean trySetPos(Pose2D pose) {
        if (matchPose == null) {
            pinpoint.setPosition(pose);
            return true;
        }
        if (pinpoint == null || !MatchPose.finite(pose)
                || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        livePose = null;
        matchPose.resetDelta();
        resetControllers();
        try {
            pinpoint.setPosition(pose);
            pinpointStatus = "Pose written; awaiting live reading";
            return true;
        } catch (RuntimeException fault) {
            pinpointStatus = "Write failed: " + fault;
            return false;
        }
    }

    double robotX;
    double robotY;
    double robotHeading;

    public void updateAprilTags() {
        AprilTagGameDatabase.getBioBuzzTagLibrary();

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            telemetry.addData("Limelight", "Null result");
            return;
        }

        telemetry.addData("Valid", result.isValid());
        telemetry.addData("Pipeline", result.getPipelineIndex());

        List<LLResultTypes.FiducialResult> detections =
                result.getFiducialResults();

        telemetry.addData("Detected Tags", detections.size());
        telemetry.addData("Pose Tags", result.getBotposeTagCount());

        telemetry.addData("Botpose", result.getBotpose());

        for (LLResultTypes.FiducialResult detection : detections) {
            telemetry.addData("Tag ID", detection.getFiducialId());
        }
    }

    public void reportHives() {
        if (hivePreview == null) hivePreview = new HivePreview();
        hivePreview.report(livePose, telemetry);
    }

    public boolean checkCell(CellGate gate) {
        try {
            gate.update(System.nanoTime() / 1_000_000, limelight.getLatestResult());
        } catch (RuntimeException fault) {
            gate.cameraFault();
            telemetry.addData("Auto camera fault", fault.toString());
        }
        telemetry.addData("CELL gate", gate.status());
        telemetry.addData("CELL / Pipeline", gate.pipeline());
        telemetry.addData("CELL / Camera age (ms)", gate.ageMs());
        telemetry.addData("CELL / Visible tags", gate.seen());
        telemetry.addData("CELL / Stable frames", gate.frames());
        telemetry.addData("CELL / UP (0-1)", gate.open() ? 1 : 0);
        telemetry.addData("Expected tags", gate.ids());
        telemetry.addData("Matching tags", gate.count());
        if (gate.count() > 0) {
            telemetry.addData("Tag height min (in)", gate.minHeightIn());
            telemetry.addData("Tag height max (in)", gate.maxHeightIn());
            telemetry.addData("Tag lateral max (in)", gate.lateralIn());
            telemetry.addData("Tag forward (in)", gate.forwardIn());
        }
        return gate.open();
    }

    public void preloadOutputs(boolean spin, boolean feed) {
        pollenTurret.setEnabled(spin);
        nectarTurret.setEnabled(false);
        boolean transport = spin && feed;
        collect(transport ? COLLECTOR_DUTY : 0);
        feedShooters(transport, transport);
    }


    public boolean moveToRot(double targetX, double targetY, double targetRad) {
        return moveToRot(targetX, targetY, targetRad, false);
    }

    public boolean moveToRot(
            double targetX,
            double targetY,
            double targetRad,
            boolean debug
    ) {
        if (matchPose != null && !hasFieldPose()) {
            drive.stop();
            resetControllers();
            return false;
        }
        Pose2D currentPose = getPos();

        double currentFieldX = currentPose.getX(DistanceUnit.MM);
        double currentFieldY = currentPose.getY(DistanceUnit.MM);
        double currentHeading = currentPose.getHeading(AngleUnit.RADIANS);

        double fieldXError = targetX - currentFieldX;
        double fieldYError = targetY - currentFieldY;
        double distanceError = Math.hypot(fieldXError, fieldYError);
        double headingError = AngleUnit.normalizeRadians(targetRad - currentHeading);

        double robotForwardError = fieldXError * Math.cos(currentHeading)
                + fieldYError * Math.sin(currentHeading);
        double robotLeftError = -fieldXError * Math.sin(currentHeading)
                + fieldYError * Math.cos(currentHeading);

        boolean atTarget = distanceError <= moveToThreshold
                && Math.abs(headingError) <= rotateToThreshold;
        if (atTarget) {
            drive.stop();

            resetControllers();
            return true;
        }

        double controllerDt = Range.clip(updateDTSeconds, 1e-4, .1);
        double forwardPower = yDriveController.calculate(robotForwardError, 0.0, controllerDt);
        double leftPower = xDriveController.calculate(robotLeftError, 0.0, controllerDt);
        double hyp = Math.hypot(forwardPower, leftPower);
        double counterclockwisePower = rDriveController.calculate(headingError, 0.0, controllerDt);

        if (hyp > maxTranslationPower && hyp > 0.0) {
            double translationScale = maxTranslationPower / hyp;
            forwardPower *= translationScale;
            leftPower *= translationScale;
        }
//        // apply punch
//        if (hyp > minPunchApplication && hyp < maxPunchApplication) {
//            double scale = punch / hyp;
//            forwardPower *= scale;
//            leftPower *= scale;
//        }

        counterclockwisePower = Range.clip(
                counterclockwisePower,
                -maxRotationPower,
                maxRotationPower);

        DriveSignal driveSignal = new DriveSignal(
                forwardPower, leftPower, counterclockwisePower);
        driveRobotRelative(driveSignal);

        telemetry.addData("forward", driveSignal.getForward());
        telemetry.addData("left", driveSignal.getLeft());
        return false;
    }

    public boolean pathfindTest(double targetX, double targetY) {
        if (matchPose != null && !hasFieldPose()) {
            drive.stop();
            return false;
        }
        Node goal = new Node(targetX, targetY);

        boolean goalChanged = lastPathfindGoal == null ||
                        Math.abs(lastPathfindGoal.x - targetX) > 1.0 ||
                        Math.abs(lastPathfindGoal.y - targetY) > 1.0;

        if (lastAStarPath == null || lastAStarPath.isEmpty() || goalChanged) {
            pathIndex = 0;
            lastAStarPath = drivePathfinder.eval(new Node(getX(), getY()), goal);
            lastPathfindGoal = goal;
        }

        if (lastAStarPath == null || lastAStarPath.isEmpty()) {
            throw new RuntimeException("pathfind fail (impossible target)");
//            return false;
        }

        Node bestNode = null;
        int bestIndex = pathIndex;

        double targetDist = 80;
        int maxSearchNodes = 15;
        double traveled = 0;

        for (int i = 0; i < maxSearchNodes; i++) {
            int index = pathIndex + i;

            if (index >= lastAStarPath.size()) {
                break;
            }

            Node node = lastAStarPath.get(index);

            if (i == 0) {
                traveled = MathHelper.approxDistanceTo(getX(), getY(), node.x, node.y);
            } else {
                Node previous = lastAStarPath.get(index - 1);
                traveled += MathHelper.approxDistanceTo(previous.x, previous.y, node.x, node.y);
            }

            bestNode = node;
            bestIndex = index;

            if (traveled >= targetDist) {
                break;
            }
        }

        if (bestNode != null) {
            pathIndex = bestIndex;

            telemetry.addData("best x", bestNode.x);
            telemetry.addData("best y", bestNode.y);
            telemetry.addData("path index", pathIndex);
            telemetry.addData("path size", lastAStarPath.size());

            return moveToRot(bestNode.x, bestNode.y, 0, true);
        }

        return false;
    }

    public DriveSignal fieldDriverSignal(Gamepad pad) {
        double headingRad = getHeadingRad();
        DriveSignal request = DriveSignal.fromFieldDriver(pad.left_stick_x, pad.left_stick_y,
                pad.right_stick_x, alliance, headingRad);
        telemetry.addData("Drive frame", Double.isFinite(headingRad) && alliance != null
                ? "Field / " + alliance : "Translation paused - check Pinpoint and alliance");
        telemetry.addData("Drive request / Forward", request.getForward());
        telemetry.addData("Drive request / Left", request.getLeft());
        telemetry.addData("Drive request / CCW", request.getCounterclockwise());
        return request;
    }

    public WheelPowers driveRobotRelative(DriveSignal requestedSignal) {
        WheelPowers wheelPowers = MecanumMixer.mix(requestedSignal);
        drive.setDrivePowers(
                wheelPowers.getFrontLeft(),
                wheelPowers.getFrontRight(),
                wheelPowers.getBackLeft(),
                wheelPowers.getBackRight());
        if (recording != null) {
            recordedDrive = requestedSignal;
            recordedPowers = wheelPowers;
        }
        return wheelPowers;
    }

    public void resetControllers() {
        xDriveController.reset();
        yDriveController.reset();
        rDriveController.reset();
    }
}
