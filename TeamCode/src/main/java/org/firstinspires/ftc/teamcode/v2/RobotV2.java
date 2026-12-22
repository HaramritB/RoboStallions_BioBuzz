package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.FieldGeometry;
import org.firstinspires.ftc.teamcode.Robot;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * V2 robot layer. Reuses Robot for hardware mapping, the gate controller, drive math and the
 * flywheel controller (both shooter motors), and replaces the sensing:
 *
 *  - MANUAL bulk caching, cleared once per loop (Robot uses AUTO, so repeated encoder reads in
 *    one loop each cost another hub transaction).
 *  - Ball sensor: distance only, one I2C read per loop instead of color + distance.
 *  - Vision: reads the upward HIVE CELL's tag cluster distance (HiveTargetV2).
 *  - Shooter: F scaled by battery voltage; RPM from a filtered distance (ShotDistanceFilterV2).
 *
 * The original Robot/TeleOp/AutoPath code paths are untouched.
 */
public final class RobotV2 {

    public static final String VERSION = "BIOBUZZ-V2-ONE-PERSON-2026-11-12";

    // The tuner and V2 share Robot.SHOOTER_F_REFERENCE_VOLTS (13.3 V).
    public static double VOLTAGE_REFRESH_MS = 500;
    /** Rewrite the hub PIDF only when compensated F changes by more than this fraction. */
    public static double F_REWRITE_FRACTION = 0.01;
    /** Tight window for hold-to-shoot (the original TeleOp window was +/-100 RPM). */
    public static double AT_SPEED_RPM = 50;
    /** Per-OpMode window; Auto keeps 50 RPM while TeleOp can use a tighter indication. */
    public double atSpeedToleranceRpm = AT_SPEED_RPM;
    public static double FORCE_MIN_RPM_FRACTION = 0.90;

    // Field geometry (HIVE / CELL positions, field size, park corner) lives in FieldGeometry,
    // shared with AutoPath. These delegate for existing callers.
    public static double fieldCenterIn() { return FieldGeometry.centerIn(); }
    public static double hiveXIn() { return FieldGeometry.hiveXIn(); }
    public static double cellYIn(boolean farHalf) { return FieldGeometry.cellYIn(farHalf); }
    /**
     * Re-localize (right stick click) only if odometry already puts the robot within this distance
     * of the park-corner pose and it is nearly stopped, so a stray click mid-field does nothing.
     */
    public static double RELOCALIZE_MAX_ERROR_IN = 36.0;
    public static double RELOCALIZE_MAX_SPEED_IN_S = 3.0;
    /**
     * 2026-12-06: when odometry has drifted so far that the 36 in check refuses (the red tag mix-up
     * pulled the pose 40+ in off, so re-localizing never worked in either red match), a SECOND click
     * within this long re-localizes anyway. The heading and stopped checks still apply.
     */
    public static double RELOCALIZE_CONFIRM_MS = 2000;
    private double relocalizeDistanceRefusedMs = Double.NEGATIVE_INFINITY;
    public String relocalizeStatus = "not used";
    private double lastRawX = Double.NaN, lastRawY = Double.NaN, lastRawMs = Double.NaN;
    double rawSpeedInS = Double.NaN;
    /** Which of our HIVE's CELLS shot distance targets: the one on the robot's half of the field. */
    public boolean aimFarCell;
    private boolean aimCellChosen;

    public final Robot robot = new Robot();
    public final HiveTargetV2 hive = new HiveTargetV2();
    public final ShotDistanceFilterV2 distanceFilter = new ShotDistanceFilterV2();

    private HardwareMap hardwareMap;
    private List<LynxModule> hubs = new ArrayList<>();
    private GoBildaPinpointDriver pinpoint;

    // Pose (field inches, heading CCW radians).
    public boolean poseValid;
    public double xIn = Double.NaN, yIn = Double.NaN, headingRad = Double.NaN, omegaRadS;
    public String poseStatus = "not read";

    // Vision.
    public boolean cameraUsable;
    public boolean frameFresh;
    public double frameTimestamp = Double.NaN;
    public double frameAgeMs = Double.NaN;
    public String visionStatus = "not read";
    public int rawTagCount;
    private final List<HiveTargetV2.Tag> tags = new ArrayList<>();
    private Robot.Alliance hiveAlliance;

    // Shooter.
    public double batteryVolts = Double.NaN;
    public double appliedF = Double.NaN;
    private double shooterP = Robot.SHOOTER_P;
    private double shooterReferenceF = Robot.SHOOTER_F;
    private double lastVoltageMs = Double.NEGATIVE_INFINITY;
    public double shotDistanceM = Double.NaN;
    public double baseRpm = Robot.TELEOP_DEFAULT_RPM;

    private double lastLed = Double.NaN;

    // Loop timing.
    public double loopMs, loopMsAvg, loopMsMax;
    private double lastLoopMs = Double.NaN, maxWindowStartMs;
    private double windowMax;

    public static double nowMs() {
        return System.nanoTime() / 1e6;
    }

    // =========================================================== init

    /** Full robot including drivetrain (TeleOp). Never resets the Pinpoint. */
    public void initTeleOp(HardwareMap hw) {
        hardwareMap = hw;
        robot.init(hw, false);
        finishInit();
    }

    /** Mechanisms only; Pedro owns the drivetrain (Auto). */
    public void initMechanisms(HardwareMap hw) {
        hardwareMap = hw;
        robot.initMechanismsOnly(hw, false);
        finishInit();
    }

    private void finishInit() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.clearBulkCache();
        }
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        hive.reset();
    }

    public void setAlliance(Robot.Alliance alliance) {
        if (alliance != robot.alliance || hiveAlliance != alliance) {
            robot.alliance = alliance;
            hiveAlliance = alliance;
            hive.reset();
            distanceFilter.reset();
        }
        aimCellChosen = false;
        chooseAimCell();
    }

    /** Choose our HIVE's CELL on the robot's half (START half y < center, else far half). */
    public void chooseAimCell() {
        boolean far = poseValid ? FieldGeometry.aimFarCell(yIn, aimFarCell, aimCellChosen) : aimFarCell;
        aimFarCell = far;
        aimCellChosen = aimCellChosen || poseValid;
    }

    /**
     * Park-corner pose for re-localizing: the field corner next to the alliance parking zone, with the
     * robot pressed square into it. Heading snaps to the nearest 90 degrees.
     */
    public static double[] parkCornerPose(Robot.Alliance alliance, double headingRad) {
        return FieldGeometry.parkCornerPose(); // Same corner for both alliances, always facing the far wall.
    }

    /**
     * Why a re-localize click is refused, or null to accept it. Checked in order: facing the far wall,
     * stopped, then near the corner unless {@code confirmed} (second click within RELOCALIZE_CONFIRM_MS).
     */
    public static String relocalizeRefusal(double errorIn, double headingErrorDeg, double speedInS, boolean confirmed) {
        if (!(headingErrorDeg <= FieldGeometry.RELOCALIZE_MAX_HEADING_ERROR_DEG)) {
            return String.format(Locale.US, "refused: face the far wall (heading off by %.0f deg)", headingErrorDeg);
        }
        if (!(speedInS <= RELOCALIZE_MAX_SPEED_IN_S)) {
            return String.format(Locale.US, "refused: moving %.1f in/s", speedInS);
        }
        if (!confirmed && !(errorIn <= RELOCALIZE_MAX_ERROR_IN)) {
            return String.format(Locale.US, "refused: odometry %.0f in from the park corner; click AGAIN within %.0f s if the robot IS in the corner",
                    errorIn, RELOCALIZE_CONFIRM_MS / 1000);
        }
        return null;
    }

    /**
     * Right stick click: reset the Pinpoint pose to the park corner, if facing the far wall, stopped and
     * plausibly there (odometry within 36 in), or on a second click within 2 s.
     */
    public boolean relocalizeAtParkCorner() {
        if (pinpoint == null || !poseValid) {
            relocalizeStatus = "refused: no Pinpoint pose";
            return false;
        }
        double[] corner = parkCornerPose(robot.alliance, headingRad);
        double error = Math.hypot(corner[0] - xIn, corner[1] - yIn);
        double speed = Double.isFinite(rawSpeedInS) ? rawSpeedInS : 0;
        double headingError = FieldGeometry.headingErrorFromFarWallDeg(headingRad);
        double now = nowMs();
        boolean confirmed = now - relocalizeDistanceRefusedMs <= RELOCALIZE_CONFIRM_MS;
        String refusal = relocalizeRefusal(error, headingError, speed, confirmed);
        if (refusal != null) {
            relocalizeStatus = refusal;
            boolean distance = refusal.startsWith("refused: odometry");
            relocalizeDistanceRefusedMs = distance ? now : Double.NEGATIVE_INFINITY;
            return false;
        }
        relocalizeDistanceRefusedMs = Double.NEGATIVE_INFINITY;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, corner[0], corner[1], AngleUnit.RADIANS, corner[2]));
        relocalizeStatus = String.format(Locale.US, "OK: moved %.1f in to (%.1f, %.1f, %.0f deg)",
                error, corner[0], corner[1], Math.toDegrees(corner[2]));
        setPose(corner[0], corner[1], corner[2], omegaRadS, true);
        poseStatus = "RELOCALIZED";
        lastRawX = Double.NaN;
        return true;
    }

    // =========================================================== per loop

    /** First call every loop: fresh hub data and loop timing. */
    public void beginLoop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = nowMs();
        if (Double.isFinite(lastLoopMs)) {
            loopMs = now - lastLoopMs;
            loopMsAvg = loopMsAvg == 0 ? loopMs : 0.9 * loopMsAvg + 0.1 * loopMs;
            windowMax = Math.max(windowMax, loopMs);
            if (now - maxWindowStartMs > 2000) {
                loopMsMax = windowMax;
                windowMax = 0;
                maxWindowStartMs = now;
            }
        }
        lastLoopMs = now;
    }

    /** TeleOp pose source. Reads the existing Pinpoint pose without resetting it. */
    public void readPinpoint() {
        if (pinpoint == null) {
            poseValid = false;
            poseStatus = "MISSING: configure Pinpoint as pinpoint";
            return;
        }
        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            poseValid = false;
            poseStatus = status.toString();
            return;
        }
        double rawXIn = pinpoint.getPosX(DistanceUnit.INCH);
        double rawYIn = pinpoint.getPosY(DistanceUnit.INCH);
        double rawHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
        double now = nowMs();
        if (Double.isFinite(lastRawMs) && now > lastRawMs && Double.isFinite(lastRawX)) {
            double moved = Math.hypot(rawXIn - lastRawX, rawYIn - lastRawY);
            double dt = (now - lastRawMs) / 1000.0;
            rawSpeedInS = moved / dt;
        }
        lastRawX = rawXIn; lastRawY = rawYIn; lastRawMs = now;
        setPose(rawXIn, rawYIn, rawHeadingRad,
                pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS), true);
        poseStatus = poseValid ? "PINPOINT READY" : "PINPOINT INVALID SAMPLE";
    }

    /** Auto pose source (Pedro follower pose, same Pinpoint frame). */
    public void setPose(double x, double y, double heading, double omega, boolean valid) {
        poseValid = valid && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
        xIn = x;
        yIn = y;
        headingRad = heading;
        omegaRadS = Double.isFinite(omega) ? omega : 0;
        if (valid && !poseValid) poseStatus = "INVALID POSE";
        else if (valid) poseStatus = "PEDRO";
    }

    public void readVision() {
        frameFresh = false;
        cameraUsable = false;
        rawTagCount = 0;
        tags.clear();
        Limelight3A ll = robot.Limelight;
        if (hiveAlliance != robot.alliance) setAlliance(robot.alliance);
        if (ll == null) {
            visionStatus = "MISSING: hardware config name must be Limelight";
            hive.update(null, robot.alliance);
            return;
        }
        if (!ll.isRunning() || !ll.isConnected()) {
            visionStatus = "NO CAMERA UPDATES: check USB/power/config";
            hive.update(null, robot.alliance);
            return;
        }
        LLResult result = ll.getLatestResult();
        if (result == null) {
            visionStatus = "NO RESULT RECEIVED";
            hive.update(null, robot.alliance);
            return;
        }
        long staleness = result.getStaleness();
        if (staleness >= Robot.LIMELIGHT_STALE_MS) {
            visionStatus = "STALE RESULT";
            hive.update(null, robot.alliance);
            return;
        }
        if (result.getPipelineIndex() != Robot.LIMELIGHT_PIPELINE) {
            visionStatus = "WRONG PIPELINE: expected " + Robot.LIMELIGHT_PIPELINE;
            hive.update(null, robot.alliance);
            return;
        }
        cameraUsable = true;
        if (!result.isValid() || result.getFiducialResults() == null) {
            visionStatus = "NO APRILTAGS";
            hive.update(null, robot.alliance);
            return;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            rawTagCount++;
            double distance = Double.NaN;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose != null) {
                Position p = pose.getPosition().toUnit(DistanceUnit.METER);
                double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                // The SDK returns an all-zero pose when the pipeline has no pose data.
                if (Double.isFinite(d) && d > 0) distance = d;
            }
            tags.add(new HiveTargetV2.Tag(tag.getFiducialId(), tag.getTargetXDegrees(),
                    tag.getTargetYDegrees(), distance));
        }
        hive.update(tags, robot.alliance);
        if (hive.cell == HiveTargetV2.Cell.NONE) {
            visionStatus = "TAGS SEEN BUT NONE FOR " + robot.alliance;
            return;
        }
        double ts = result.getTimestamp();
        if (!Double.isFinite(ts) || ts == 0) ts = result.getControlHubTimeStamp();
        frameFresh = ts != frameTimestamp;
        frameTimestamp = ts;
        frameAgeMs = staleness + result.getCaptureLatency() + result.getTargetingLatency()
                + result.getParseLatency();
        visionStatus = hive.bothCellsVisible ? "BOTH CELLS VISIBLE" : "HIVE CELL VISIBLE";
    }

    /** One I2C read (distance) instead of color + distance. Drives the pollen LED. */
    public void readBall() {
        DistanceSensor sensor = robot.ballDistanceSensor;
        if (sensor == null) {
            robot.ballPresent = false;
            robot.ballDistanceCm = Double.NaN;
        } else {
            double d = sensor.getDistance(DistanceUnit.CM);
            robot.ballDistanceCm = d;
            robot.ballPresent = Double.isFinite(d) && d > 0 && d < Robot.BALL_PRESENT_CM;
        }
        refreshLed();
    }

    /** True while the X shooting sequence is running: the LED shows purple instead of pollen state. */
    public boolean shootingIndicator;

    /** Purple while shooting; otherwise green with pollen present, red without. */
    public static double ledColor(boolean shooting, boolean ballPresent) {
        return shooting ? Robot.LED_VIOLET : ballPresent ? Robot.LED_GREEN : Robot.LED_RED;
    }

    /** Writes the LED only when its color changes. */
    public void refreshLed() {
        double led = ledColor(shootingIndicator, robot.ballPresent);
        if (robot.led != null && led != lastLed) {
            robot.led.setPosition(led);
            lastLed = led;
        }
    }

    // =========================================================== shooter

    /**
     * Per-OpMode tune: V2 TeleOp can test new gains without changing the Auto/A-B baseline. The gains
     * go to the software flywheel controller (both motors); nothing is written to the hub.
     */
    public void setShooterTune(double p, double referenceF) {
        if (!Double.isFinite(p) || p < 0 || !Double.isFinite(referenceF) || referenceF < 0) {
            throw new IllegalArgumentException("Shooter gains must be finite and nonnegative");
        }
        shooterP = p;
        shooterReferenceF = referenceF;
        appliedF = Robot.compensatedShooterF(referenceF, batteryVolts);
        robot.batteryVolts = batteryVolts;
        robot.noteShooterPIDF(shooterP, appliedF);
        lastVoltageMs = Double.NEGATIVE_INFINITY;
    }

    /** Re-reads battery voltage now and then and scales the controller's F (and kS) to match. */
    public void refreshVoltage() {
        double now = nowMs();
        if (now - lastVoltageMs < VOLTAGE_REFRESH_MS || hardwareMap == null) return;
        lastVoltageMs = now;
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0) lowest = Math.min(lowest, v);
        }
        if (Double.isInfinite(lowest)) return;
        batteryVolts = lowest;
        robot.batteryVolts = lowest; // kS compensation in Robot.
        double f = Robot.compensatedShooterF(shooterReferenceF, lowest);
        if (Double.isNaN(appliedF) || Math.abs(f - appliedF) > F_REWRITE_FRACTION * appliedF) {
            appliedF = f;
            robot.noteShooterPIDF(shooterP, f);
        }
    }

    public static double compensatedF(double volts) {
        return Robot.compensatedShooterF(Robot.SHOOTER_F, volts);
    }

    /**
     * Updates the filtered shot distance. With tags in view it is the Limelight camera-to-tag distance,
     * the same measure the RPM table was recorded with (2026-11-28); otherwise the odometry range to
     * the aimed CELL converted to that measure (FieldGeometry.shotDistanceM).
     */
    public double updateShotDistance() {
        chooseAimCell();
        double fresh = frameFresh && hive.cell != HiveTargetV2.Cell.NONE && Double.isFinite(hive.distanceM)
                ? hive.distanceM : Double.NaN;
        double odometry = Double.NaN;
        if (poseValid) {
            double rangeIn = FieldGeometry.rangeToCellIn(xIn, yIn, headingRad, aimFarCell);
            odometry = FieldGeometry.shotDistanceM(rangeIn);
            if (Double.isFinite(fresh) && Double.isFinite(rawSpeedInS) && rawSpeedInS < 6) {
                FieldGeometry.learnShotHeight(fresh, rangeIn); // Calibrates the no-tag fallback.
            }
        }
        shotDistanceM = distanceFilter.update(nowMs(), fresh, odometry);
        return shotDistanceM;
    }

    /** Commands the flywheel. baseRpmOverride (finite) latches a burst's RPM. */
    public void runShooter(boolean on, double trimRpm, double baseRpmOverride) {
        baseRpm = Double.isFinite(baseRpmOverride) ? baseRpmOverride : Robot.rpmForDistance(shotDistanceM);
        robot.shooterOn = on;
        robot.rpmTrim = trimRpm;
        robot.updateShooter(baseRpm);
    }

    public double commandedRpm() {
        return robot.targetRpm + robot.rpmTrim;
    }

    public boolean atSpeed() {
        return robot.shooterOn && Math.abs(robot.shooterRpm() - commandedRpm()) <= atSpeedToleranceRpm;
    }

    public boolean nearSpeed() {
        return robot.shooterOn && robot.shooterRpm() >= FORCE_MIN_RPM_FRACTION * commandedRpm();
    }

    // =========================================================== telemetry

    public void addTelemetry(Telemetry t) {
        t.addData("Code", VERSION);
        t.addData("Loop", "%.1f ms avg / %.1f ms max (2 s)", loopMsAvg, loopMsMax);
        t.addData("Pose", poseValid ? String.format(Locale.US, "%.1f, %.1f in, %.1f deg (%s)",
                xIn, yIn, Math.toDegrees(headingRad), poseStatus) : poseStatus);
        t.addData("Vision", "%s; raw tags %d", visionStatus, rawTagCount);
        t.addData("HIVE cell", "%s (%d tags)%s", HiveTargetV2.label(hive.cell, robot.alliance), hive.tagsUsed,
                hive.bothCellsVisible ? String.format(Locale.US, "; ty low %.1f / high %.1f",
                        hive.lowTyDeg, hive.highTyDeg) : "");
        t.addData("Target CELL", "%s half -> (%.1f, %.1f), %.1f in away", aimFarCell ? "FAR" : "START",
                hiveXIn(), cellYIn(aimFarCell), FieldGeometry.rangeToCellIn(xIn, yIn, headingRad, aimFarCell));
        t.addData("Relocalize", "right stick click at the park corner: %s", relocalizeStatus);
        t.addData("Shot distance", "%s m (%s); no-tag fallback height %.1f in (%d samples)", Double.isFinite(shotDistanceM)
                ? String.format(Locale.US, "%.2f", shotDistanceM) : "--", distanceFilter.source,
                FieldGeometry.shotHeightIn(), FieldGeometry.shotHeightSamples());
        t.addData("Shooter", "%s %.0f / %.0f RPM (base %.0f, trim %+.0f) %s", robot.shooterOn ? "ON" : "OFF",
                robot.shooterRpm(), commandedRpm(), baseRpm, robot.rpmTrim, atSpeed() ? "AT SPEED" : "");
        t.addData("RPM error", "%+.1f RPM; at-speed band +/-%.0f RPM",
                robot.shooterRpm() - commandedRpm(), atSpeedToleranceRpm);
        t.addData("Flywheel control", "%s %s%s; %s", robot.flywheel.mode,
                robot.shooterFeedBoost ? "BOOST (full power)" : robot.shooterSoftwareControl ? "HOLD (F+P)" : "OFF",
                Double.isFinite(robot.shooterCommandedPower) && robot.shooterSoftwareControl
                        ? String.format(Locale.US, " %.2f", robot.shooterCommandedPower) : "",
                robot.shooterMotorStatus());
        String fault = robot.shooterFault();
        if (!fault.isEmpty()) t.addLine(fault);
        t.addData("Battery / F", "%.2f V / F=%.2f", batteryVolts, appliedF);
        t.addData("Shooter tune", "P=%.0f I=%.0f D=%.0f; reference F=%.2f at %.1f V",
                shooterP, Robot.SHOOTER_I, Robot.SHOOTER_D, shooterReferenceF, Robot.SHOOTER_F_REFERENCE_VOLTS);
    }
}
