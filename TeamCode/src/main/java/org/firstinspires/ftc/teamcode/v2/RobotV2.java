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
import org.firstinspires.ftc.teamcode.CameraPoseCorrector;
import org.firstinspires.ftc.teamcode.FieldGeometry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * V2 robot layer. Reuses Robot for hardware mapping, the gate controller, drive math, turret soft
 * limits / stall detection and the shooter's velocity PIDF, and replaces the sensing and aiming:
 *
 *  - MANUAL bulk caching, cleared once per loop (Robot uses AUTO, so repeated encoder reads in
 *    one loop each cost another hub transaction).
 *  - Ball sensor: distance only, one I2C read per loop instead of color + distance.
 *  - Vision: aims at the upward HIVE CELL's tag cluster only (HiveTargetV2).
 *  - Turret: field-anchored aim from odometry (FieldAimV2).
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
    /**
     * Height of the HIVE tags above the camera lens, inches. 0 = treat the straight-line tag
     * distance as horizontal range for aiming (small error). The RPM table always uses
     * straight-line distance, exactly as it was measured.
     */
    public static double TAG_HEIGHT_ABOVE_CAMERA_IN = 0.0;

    // ---- Odometry-only turret aim (TeleOp, 2026-11-14). The Limelight still gives shot distance.
    /**
     * Physical direction of turret encoder 0, degrees clockwise from the robot front. The team zeros
     * the turret pointing straight BACKWARD (AutoPath INIT, carried into TeleOp), so 180.
     */
    public static double TURRET_ZERO_DIRECTION_DEG = BioBuzzAutoConfig.TURRET_ZERO_DIRECTION_DEG;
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
    /** True in TeleOp: aim from odometry at the fixed HIVE position, never from the camera. */
    public boolean odometryAim;
    public String relocalizeStatus = "not used";
    public String turretZeroSource = "INIT position";
    /**
     * Camera drift correction (2026-11-28): the Limelight (on the turret) corrects the odometry pose
     * from the bearing to a CELL's tags; the turret still aims from the (corrected) pose every loop.
     */
    public final CameraPoseCorrector camera = new CameraPoseCorrector();
    /** TeleOp camera diagnostics CSV (one row per fresh frame); null outside TeleOp. */
    public CameraLogV2 cameraLog;
    /** Raw Pinpoint pose before the camera correction. */
    public double rawXIn = Double.NaN, rawYIn = Double.NaN, rawHeadingRad = Double.NaN;
    private double lastRawX = Double.NaN, lastRawY = Double.NaN, lastRawMs = Double.NaN;
    double rawSpeedInS = Double.NaN;
    public double lastTagOffsetDeg = Double.NaN;
    /** Which of our HIVE's CELLS the turret aims at: the one on the robot's half of the field. */
    public boolean aimFarCell;
    private boolean aimCellChosen;

    public final Robot robot = new Robot();
    public final HiveTargetV2 hive = new HiveTargetV2();
    public final FieldAimV2 aim = new FieldAimV2(robot.turretGains, RobotV2::nowMs);
    public final ShotDistanceFilterV2 distanceFilter = new ShotDistanceFilterV2();
    private final FieldAimV2.Inputs aimInputs = new FieldAimV2.Inputs();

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
    /** Tags in the latest Limelight frame (camera log). */
    List<HiveTargetV2.Tag> lastTags() { return tags; }
    private Robot.Alliance hiveAlliance;

    // Shooter.
    public double batteryVolts = Double.NaN;
    public double appliedF = Double.NaN;
    private double shooterP = Robot.SHOOTER_P;
    private double shooterReferenceF = Robot.SHOOTER_F;
    private double lastVoltageMs = Double.NEGATIVE_INFINITY;
    public double shotDistanceM = Double.NaN;
    public double baseRpm = Robot.TELEOP_DEFAULT_RPM;

    // Turret.
    public String turretMode = "AUTO";
    private double lastLed = Double.NaN;

    // Loop timing.
    public double loopMs, loopMsAvg, loopMsMax;
    private double lastLoopMs = Double.NaN, maxWindowStartMs;
    private double windowMax;

    public static double nowMs() {
        return System.nanoTime() / 1e6;
    }

    // =========================================================== init

    /** Full robot including drivetrain (TeleOp). Never resets the turret encoder or the Pinpoint. */
    public void initTeleOp(HardwareMap hw) {
        hardwareMap = hw;
        robot.init(hw, false);
        // TeleOp starts where AutoPath ended: keep its turret zero (pointing backward) when there is one.
        turretZeroSource = robot.adoptCarriedTurretReference() ? "from AutoPath (backward)" : "INIT position";
        odometryAim = true;
        finishInit();
        cameraLog = CameraLogV2.open();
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
            aim.clearTarget();
        }
        if (odometryAim) {
            aimCellChosen = false;
            chooseAimCell();
        }
    }

    /** Aim at our HIVE's CELL on the robot's half (START half y < center, else far half). */
    public void chooseAimCell() {
        if (!odometryAim) return;
        boolean far = poseValid ? FieldGeometry.aimFarCell(yIn, aimFarCell, aimCellChosen) : aimFarCell;
        if (!aimCellChosen || far != aimFarCell) {
            aimFarCell = far;
            aim.setFieldTarget(hiveXIn(), cellYIn(far));
        }
        aimCellChosen = aimCellChosen || poseValid;
    }

    /** Turret angle clockwise from the robot front (encoder angle plus the zero direction). */
    public double turretPhysicalDeg() {
        return robot.turretDegrees() + (odometryAim ? TURRET_ZERO_DIRECTION_DEG : 0);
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
     * plausibly there (odometry within 36 in, raw or camera-corrected), or on a second click within 2 s.
     */
    public boolean relocalizeAtParkCorner() {
        if (pinpoint == null || !poseValid) {
            relocalizeStatus = "refused: no Pinpoint pose";
            if (cameraLog != null) cameraLog.event("relocalize-refused-nopose", this);
            return false;
        }
        double[] corner = parkCornerPose(robot.alliance, headingRad);
        double error = Math.hypot(corner[0] - xIn, corner[1] - yIn);
        double rawError = Math.hypot(corner[0] - rawXIn, corner[1] - rawYIn);
        if (Double.isFinite(rawError)) error = Math.min(error, rawError);
        double speed = Math.hypot(aim.chassisVxInS, aim.chassisVyInS);
        double headingError = FieldGeometry.headingErrorFromFarWallDeg(headingRad);
        double now = nowMs();
        boolean confirmed = now - relocalizeDistanceRefusedMs <= RELOCALIZE_CONFIRM_MS;
        String refusal = relocalizeRefusal(error, headingError, speed, confirmed);
        if (refusal != null) {
            relocalizeStatus = refusal;
            boolean distance = refusal.startsWith("refused: odometry");
            relocalizeDistanceRefusedMs = distance ? now : Double.NEGATIVE_INFINITY;
            if (cameraLog != null) cameraLog.event(distance ? "relocalize-refused-distance"
                    : refusal.startsWith("refused: moving") ? "relocalize-refused-moving" : "relocalize-refused-heading", this);
            return false;
        }
        relocalizeDistanceRefusedMs = Double.NEGATIVE_INFINITY;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, corner[0], corner[1], AngleUnit.RADIANS, corner[2]));
        relocalizeStatus = String.format(Locale.US, "OK: moved %.1f in to (%.1f, %.1f, %.0f deg)",
                error, corner[0], corner[1], Math.toDegrees(corner[2]));
        setPose(corner[0], corner[1], corner[2], omegaRadS, true);
        poseStatus = "RELOCALIZED";
        aim.aimTrimDeg = 0; // A fresh pose starts without the driver's aim nudge.
        aim.poseJumped();   // The jump is not chassis motion: no turret kick, no stale vision lock.
        camera.reset();     // ...and without a camera correction (the Pinpoint is now on truth).
        rawXIn = corner[0]; rawYIn = corner[1]; rawHeadingRad = corner[2];
        lastRawX = Double.NaN;
        if (cameraLog != null) cameraLog.event("relocalize", this);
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
        rawXIn = pinpoint.getPosX(DistanceUnit.INCH);
        rawYIn = pinpoint.getPosY(DistanceUnit.INCH);
        rawHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
        double now = nowMs();
        if (Double.isFinite(lastRawMs) && now > lastRawMs && Double.isFinite(lastRawX)) {
            double moved = Math.hypot(rawXIn - lastRawX, rawYIn - lastRawY);
            double dt = (now - lastRawMs) / 1000.0;
            camera.predict(moved, dt);
            rawSpeedInS = moved / dt;
        }
        lastRawX = rawXIn; lastRawY = rawYIn; lastRawMs = now;
        setPose(camera.x(rawXIn), camera.y(rawYIn), camera.heading(rawHeadingRad),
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
        applyCameraFix();
    }

    /** Fresh frame of one CELL's tags while steady: correct the odometry pose from its bearing. */
    private void applyCameraFix() {
        if (!odometryAim || !frameFresh || !poseValid || hive.cell == HiveTargetV2.Cell.NONE) return;
        double turretDegS = robot.turret != null ? robot.turret.getVelocity() / Robot.TURRET_TICKS_PER_DEG : 0;
        int clusterId = clusterTagId(hive.cell, robot.alliance);
        boolean far = CameraPoseCorrector.clusterIsFarCell(clusterId);
        lastTagOffsetDeg = visionErrorDeg();
        if (!CameraPoseCorrector.steadyEnough(rawSpeedInS, Math.toDegrees(omegaRadS), turretDegS, frameAgeMs)) {
            camera.status = "waiting: moving too fast for a camera fix";
            if (cameraLog != null) cameraLog.frame(this, clusterId, far, turretDegS, "moving");
            return;
        }
        double[] landmark = FieldGeometry.tagLandmarkIn(visibleClusterIds(), far);
        if (landmark == null) {
            camera.status = "waiting: partial tag cluster";
            if (cameraLog != null) cameraLog.frame(this, clusterId, far, turretDegS, "partial");
            return;
        }
        boolean applied = camera.addBearing(rawXIn, rawYIn, rawHeadingRad, turretPhysicalDeg(), lastTagOffsetDeg,
                FieldAimV2.TURRET_OFFSET_FORWARD_IN, landmark[0], landmark[1]);
        if (applied) {
            setPose(camera.x(rawXIn), camera.y(rawYIn), camera.heading(rawHeadingRad), omegaRadS, true);
            poseStatus = "PINPOINT + CAMERA";
        }
        if (cameraLog != null) cameraLog.frame(this, clusterId, far, turretDegS,
                applied ? (camera.status.startsWith("re-centred") ? "recenter" : "fix") : "rejected");
    }

    /** Ids of the visible tags in the cluster HiveTargetV2 picked (the ones averaged into its tx). */
    int[] visibleClusterIds() {
        int[] ids = new int[tags.size()];
        int n = 0;
        for (HiveTargetV2.Tag t : tags) {
            if (t != null && Double.isFinite(t.txDeg) && HiveTargetV2.cellOf(t.id, robot.alliance) == hive.cell) ids[n++] = t.id;
        }
        return java.util.Arrays.copyOf(ids, n);
    }

    /** First tag id of the cluster HiveTargetV2 picked (LOW/HIGH ids of our alliance's HIVE). */
    static int clusterTagId(HiveTargetV2.Cell cell, Robot.Alliance alliance) {
        boolean red = alliance == Robot.Alliance.RED;
        boolean low = cell == HiveTargetV2.Cell.LOW_IDS;
        return red ? (low ? 30 : 34) : (low ? 38 : 42);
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

    // =========================================================== turret

    /** Turret-frame vision error for the chosen CELL, degrees clockwise, or NaN. */
    public double visionErrorDeg() {
        if (!Double.isFinite(hive.txDeg)) return Double.NaN;
        return (hive.txDeg - Robot.TURRET_AIM_OFFSET_DEG) * Robot.TURRET_VISION_POWER_SIGN;
    }

    /**
     * Vision lock (2026-11-29, team request): odometry aims the turret until our aimed CELL's tags
     * are in view, then the Limelight centers the turret on the tag cluster's center; when the tags
     * leave view (FieldAimV2.VISION_LOCK_HOLD_MS) it goes back to odometry. Needs 2+ tags of the
     * aimed CELL so a partial view cannot pull the aim off center. false = odometry only.
     */
    public static boolean VISION_LOCK = true;

    /** Turret-frame error to the aimed cluster's CENTER, degrees clockwise, or NaN (fewer than 2 tags). */
    public double lockErrorDeg() {
        if (!Double.isFinite(hive.centerTxDeg)) return Double.NaN;
        return (hive.centerTxDeg - Robot.TURRET_AIM_OFFSET_DEG) * Robot.TURRET_VISION_POWER_SIGN;
    }

    /** The frame's cluster is the CELL the turret is aiming at (odometry picks the CELL by field half). */
    boolean seeingAimedCell() {
        if (hive.cell == HiveTargetV2.Cell.NONE) return false;
        return CameraPoseCorrector.clusterIsFarCell(clusterTagId(hive.cell, robot.alliance)) == aimFarCell;
    }

    /** Horizontal range estimate for aiming, inches, or NaN. */
    public double aimRangeIn() {
        if (!Double.isFinite(hive.distanceM)) return Double.NaN;
        double d = hive.distanceM / 0.0254;
        double h = TAG_HEIGHT_ABOVE_CAMERA_IN;
        return h > 0 && d > h ? Math.sqrt(d * d - h * h) : d;
    }

    /**
     * Runs the field-anchored aim every loop (so it keeps learning from frames even under manual
     * control), then applies auto, manual or centering power through Robot's soft limits.
     */
    public void driveTurret(boolean autoAim, boolean center, double manualPower) {
        chooseAimCell();
        FieldAimV2.Inputs in = aimInputs;
        double zero = odometryAim ? TURRET_ZERO_DIRECTION_DEG : 0;
        in.turretDeg = robot.turretDegrees() + zero;
        in.turretVelDegS = robot.turret.getVelocity() / Robot.TURRET_TICKS_PER_DEG;
        in.minDeg = robot.turretMinDegrees() + zero;
        in.maxDeg = robot.turretMaxDegrees() + zero;
        in.poseValid = poseValid;
        in.xIn = xIn;
        in.yIn = yIn;
        in.headingRad = headingRad;
        in.omegaRadS = omegaRadS;
        in.cameraUsable = cameraUsable;
        if (odometryAim) {
            // Vision lock: only frames of the aimed CELL with a cluster-center estimate; the target
            // point is placed at the odometry range to that CELL (the tag distance is a slant range).
            aim.visionLock = VISION_LOCK;
            in.observationFresh = frameFresh && seeingAimedCell();
            in.errorDeg = lockErrorDeg();
            in.rangeIn = Double.NaN;
        } else {
            in.observationFresh = frameFresh && hive.cell != HiveTargetV2.Cell.NONE;
            in.errorDeg = visionErrorDeg();
            in.rangeIn = aimRangeIn();
        }
        in.frameTimestamp = frameTimestamp;
        in.frameAgeMs = frameAgeMs;
        double autoPower = aim.update(in);

        if (center) {
            turretMode = "CENTER";
            robot.turretToAngle(0);
        } else if (!autoAim) {
            turretMode = "MANUAL";
            robot.setTurretPower(manualPower);
        } else {
            turretMode = "AUTO";
            robot.setTurretPower(autoPower);
        }
    }

    public boolean aimed() {
        return turretMode.equals("AUTO") && !robot.isTurretStalled() && !robot.turretRecovering()
                && aim.aimed(turretPhysicalDeg());
    }


    // =========================================================== shooter

    /** Per-OpMode tune: V2 TeleOp can test new gains without changing the Auto/A-B baseline. */
    public void setShooterTune(double p, double referenceF) {
        if (!Double.isFinite(p) || p < 0 || !Double.isFinite(referenceF) || referenceF < 0) {
            throw new IllegalArgumentException("Shooter gains must be finite and nonnegative");
        }
        shooterP = p;
        shooterReferenceF = referenceF;
        appliedF = Robot.compensatedShooterF(referenceF, batteryVolts);
        robot.shooter.setVelocityPIDFCoefficients(shooterP, Robot.SHOOTER_I, Robot.SHOOTER_D, appliedF);
        robot.noteShooterPIDF(shooterP, appliedF);
        lastVoltageMs = Double.NEGATIVE_INFINITY;
    }

    /** Re-reads battery voltage now and then and scales the hub velocity F to match. */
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
        double f = Robot.compensatedShooterF(shooterReferenceF, lowest);
        if (Double.isNaN(appliedF) || Math.abs(f - appliedF) > F_REWRITE_FRACTION * appliedF) {
            robot.shooter.setVelocityPIDFCoefficients(shooterP, Robot.SHOOTER_I, Robot.SHOOTER_D, f);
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
        double fresh = frameFresh && hive.cell != HiveTargetV2.Cell.NONE && Double.isFinite(hive.distanceM)
                ? hive.distanceM : Double.NaN;
        double odometry = Double.NaN;
        if (aim.targetConfirmed() && poseValid) {
            double rangeIn = aim.rangeToTargetIn(xIn, yIn, headingRad);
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
        t.addData("Turret", "%s / %s; %.1f deg -> goal %.1f; trim %+.1f%s",
                turretMode, aim.state, turretPhysicalDeg(), aim.goalDeg, aim.aimTrimDeg,
                odometryAim ? " (from robot front; zero " + turretZeroSource + ")" : "");
        if (odometryAim) {
            t.addData("Aim CELL", "%s half -> (%.1f, %.1f), %.1f in away", aimFarCell ? "FAR" : "START",
                    hiveXIn(), cellYIn(aimFarCell), aim.rangeToTargetIn(xIn, yIn, headingRad));
            t.addData("Relocalize", "right stick click at the park corner: %s", relocalizeStatus);
            // Separate short line so it is never cut off: the field check for TAG_OFFSET_SIGN.
            t.addData("Tag offset", "%s (nudge aim 4 deg right: should read about -4)",
                    Double.isFinite(lastTagOffsetDeg) ? String.format(Locale.US, "%+.1f deg", lastTagOffsetDeg) : "--");
            if (cameraLog != null) t.addData("Camera log", "%s (%d rows)", cameraLog.fileName, cameraLog.rows);
            t.addData("Camera fix", "%s; correction %+.1f, %+.1f in, %+.1f deg; %d fixes, %d rejected",
                    camera.status, camera.dxIn(), camera.dyIn(), camera.dHeadingDeg(), camera.fixes, camera.rejected);
        }
        t.addData("Turret power", "applied %+.2f (P %+.2f D %+.2f FF %+.2f S %+.2f) limit=%s",
                robot.turretAppliedPower(), aim.pTerm, aim.dTerm, aim.velocityTerm, aim.staticTerm,
                robot.turretPowerLimit());
        t.addData("Target", aim.hasTarget() ? String.format(Locale.US, "(%.1f, %.1f) %s, seen %.0f ms ago",
                aim.targetX(), aim.targetY(), aim.odometryOnly ? "fixed HIVE (odometry)"
                        : aim.targetConfirmed() ? "camera" : aim.targetIsGuess() ? "guess" : "hold",
                aim.observationAgeMs()) : "none");
        t.addData("Shot distance", "%s m (%s); no-tag fallback height %.1f in (%d samples)", Double.isFinite(shotDistanceM)
                ? String.format(Locale.US, "%.2f", shotDistanceM) : "--", distanceFilter.source,
                FieldGeometry.shotHeightIn(), FieldGeometry.shotHeightSamples());
        t.addData("Shooter", "%s %.0f / %.0f RPM (base %.0f, trim %+.0f) %s", robot.shooterOn ? "ON" : "OFF",
                robot.shooterRpm(), commandedRpm(), baseRpm, robot.rpmTrim, atSpeed() ? "AT SPEED" : "");
        t.addData("RPM error", "%+.1f RPM; at-speed band +/-%.0f RPM",
                robot.shooterRpm() - commandedRpm(), atSpeedToleranceRpm);
        t.addData("Flywheel control", "%s%s", robot.shooterFeedBoost ? "FEED BOOST (full power)"
                        : robot.shooterSoftwareControl ? "FEED HOLD (F+P)" : "HUB PIDF",
                Double.isFinite(robot.shooterCommandedPower) && robot.shooterSoftwareControl
                        ? String.format(Locale.US, " %.2f", robot.shooterCommandedPower) : "");
        t.addData("Battery / F", "%.2f V / F=%.2f", batteryVolts, appliedF);
        t.addData("Shooter tune", "P=%.0f I=%.0f D=%.0f; reference F=%.2f at %.1f V",
                shooterP, Robot.SHOOTER_I, Robot.SHOOTER_D, shooterReferenceF, Robot.SHOOTER_F_REFERENCE_VOLTS);
        if (robot.isTurretStalled()) t.addLine("TURRET STALLED: check wiring, restart OpMode to reset.");
    }
}
