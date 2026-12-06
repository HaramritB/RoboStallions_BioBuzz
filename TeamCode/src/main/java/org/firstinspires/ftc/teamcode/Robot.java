
package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Color;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.function.DoubleSupplier;

public class Robot {

    public static final String CODE_VERSION =
            "BIOBUZZ-JAMGUARD-FLOWER-ON0.41-0.57-OFF0.785-0.215-2026-12-05";

    public enum Alliance { RED, BLUE }
    public enum BallColor { NONE, YELLOW, RED, BLUE }

    public static Alliance lastAlliance = Alliance.RED;

    // =========================================
    // DRIVETRAIN
    // =========================================

    public static final double DRIVE_TICKS_PER_MOTOR_REV = 384.5;
    public static final double DRIVE_GEAR_RATIO = 20.0 / 16.0;
    public static final double WHEEL_DIAMETER_IN = 96.0 / 25.4;

    public static final double DRIVE_TICKS_PER_INCH =
            DRIVE_TICKS_PER_MOTOR_REV /
                    (DRIVE_GEAR_RATIO * Math.PI * WHEEL_DIAMETER_IN);

    public static final double STRAFE_MULTIPLIER = 1.1;

    // =========================================
    // TURRET
    // =========================================

    // 1150 RPM Yellow Jacket: 28 encoder counts times its exact internal gearbox ratio.
    public static final double TURRET_MOTOR_TICKS_PER_REV = 28.0 * (1.0 + 46.0 / 11.0);
    public static final int TURRET_MOTOR_GEAR_TEETH = 12;
    public static final int TURRET_GEAR_TEETH = 84;
    public static final double TURRET_MOTOR_REVS_PER_TURRET_REV =
            (double) TURRET_GEAR_TEETH / TURRET_MOTOR_GEAR_TEETH;
    public static final double TURRET_TICKS_PER_TURRET_REV =
            TURRET_MOTOR_TICKS_PER_REV * TURRET_MOTOR_REVS_PER_TURRET_REV;
    public static final double TURRET_TICKS_PER_DEG = TURRET_TICKS_PER_TURRET_REV / 360.0;

    // Measured physical endpoints, clockwise-positive from the forward zero.

    public static final double TURRET_LIMIT_CLEARANCE_DEG = 0.0;
    //public static final int TURRET_MIN_TICKS = (int) Math.round(-270.0 * TURRET_TICKS_PER_DEG);
    //public static final int TURRET_MAX_TICKS = (int) Math.round(270.0 * TURRET_TICKS_PER_DEG);
    public static final int TURRET_MIN_TICKS = (int) Math.round(-825.0);
    public static final int TURRET_MAX_TICKS = (int) Math.round(175.0);
    public static final double TURRET_MIN_DEG = TURRET_MIN_TICKS / TURRET_TICKS_PER_DEG;
    public static final double TURRET_MAX_DEG = TURRET_MAX_TICKS / TURRET_TICKS_PER_DEG;
    //public static final int TURRET_MEASURED_MIN_TICKS = 0;
    //public static final int TURRET_MEASURED_MAX_TICKS = 1000;
    public static final int TURRET_MEASURED_MIN_TICKS = TURRET_MIN_TICKS;
    public static final int TURRET_MEASURED_MAX_TICKS = TURRET_MAX_TICKS;
    public static final double TURRET_KP = 0.02;
    public static final double TURRET_KD = 0.0;
    public static final double TURRET_KS = 0.04;
    public static final double TURRET_DEADBAND_DEG = 1.0;

    public static final double TURRET_MAX_POWER = 0.6;
    public static final double TURRET_STALL_MIN_POWER = 0.10;
    public static final double TURRET_STALL_SPEED_TICKS_S = 5.0;
    public static final long TURRET_STALL_MS = 250;
    public static final int TURRET_SNAG_CLEARANCE_TICKS = 10;
    public static final double TURRET_SNAG_BACKOFF_POWER = 0.12;
    public static final double TURRET_SEARCH_POWER = 0.15;
    public static final double TURRET_TRACK_MAX_POWER = 0.22;
    // Initial velocity feedforward from nominal no-load turret speed; tune on the robot.
    public static final double TURRET_KV = 1.0 / (1150.0 * 6.0 / TURRET_MOTOR_REVS_PER_TURRET_REV);
    // Convert Pinpoint heading and turn rate to the turret's clockwise-positive convention.
    // Flip the sign if compensation follows the chassis turn. Set to zero to disable.
    public static final double TURRET_PINPOINT_HEADING_SCALE = -1.0;
    public static final double TURRET_ROTATION_DEADBAND_DEG_S = 2.0;
    public static final long TURRET_REACQUIRE_MS = 400;
    public static final double TURRET_RETURN_MAX_POWER = 0.35;
    public static final double TURRET_RETURN_MARGIN_DEG = 5;
    public static final double TURRET_RETURN_TOLERANCE_DEG = 1;
    /**
     * AutoPath pre-aim: while no tag is in view, turn to the angle odometry predicts for the HIVE
     * (learned from earlier sightings) instead of sweeping from wherever the turret is. It also
     * counter-rotates against chassis turns (path 5 turns the robot 180 degrees on the way to the
     * 2nd shooting spot); without that the turret arrived pointing roughly away from the HIVE.
     */
    public static final double TURRET_PRE_AIM_MAX_POWER = 0.45;
    public static final double TURRET_PRE_AIM_ARRIVED_DEG = 3.0;
    /** Autonomous tracking uses TURRET_PRE_AIM_MAX_POWER beyond this error, TRACK power inside it. */
    public static final double TURRET_FAST_TRACK_ERROR_DEG = 10.0;
    /** Stopped at a shooting spot with no tag this long after reaching the prediction: sweep. */
    public static final long TURRET_PRE_AIM_SEARCH_AFTER_MS = 1000;
    /** A prediction that moves this far restarts the wait (the robot is still driving). */
    public static final double TURRET_PRE_AIM_MOVED_DEG = 10.0;

    public static final double TURRET_AIM_OFFSET_DEG = 0.0;

    // Preserve your latest camera/motor sign correction.
    public static final double TURRET_VISION_POWER_SIGN = -1.0;

    // -1 averages the horizontal offsets of all visible matching tags.
    public static final int TURRET_AIM_TAG_ID = -1;

    public static final double AIM_TOLERANCE_DEG = 3.0;

    // =========================================
    // SHOOTER - MEASURED DISTANCE/RPM TABLE, TUNED PIDF
    // =========================================

    // ServoCity 5000 Series
    // 28 ticks/revolution, 1:1 belt ratio

    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    public static final double TELEOP_DEFAULT_RPM = 3215.0;
    // Team calibration 2026-12-04 (heavier flywheel, P 320 / F 11.96). 1.43-1.66 m measured with the
    // Limelight distance, 1.70-1.95 m with the odometry fallback distance (same telemetry "Shot distance").
    // 1.53 m was written down as 3800; 3080 assumed (between 3060 at 1.48 and 3100 at 1.58).
    private static final double[] SHOOTER_DISTANCE_METERS =
            {1.43, 1.48, 1.53, 1.58, 1.63, 1.66, 1.70, 1.75, 1.80, 1.85, 1.90, 1.95};
    private static final double[] SHOOTER_DISTANCE_RPM =
            {3025, 3060, 3080, 3100, 3135, 3155, 3155, 3175, 3175, 3195, 3225, 3235};
    // Legacy color API uses the calibrated fallback; competition shots are distance-based.
    public static final double RPM_YELLOW = TELEOP_DEFAULT_RPM;
    public static final double RPM_RED = TELEOP_DEFAULT_RPM;
    public static final double RPM_BLUE = TELEOP_DEFAULT_RPM;

    public static final double SHOOTER_RPM_TOLERANCE = 100.0;
    public static final double RPM_TRIM_STEP = 50.0;

    public static final double SHOOTER_P = 320.0;
    public static final double SHOOTER_I = 0.0;
    public static final double SHOOTER_D = 0.0;
    public static final double SHOOTER_F = 11.9598;
    /** F is expressed at this fixed reference voltage; the tuner and V2 use the same scale. */
    public static final double SHOOTER_F_REFERENCE_VOLTS = 13.3;
    /**
     * V2 TeleOp's trial shooter tune (reference F at SHOOTER_F_REFERENCE_VOLTS). Flywheel Tuning
     * starts from this F, so tuner results and V2 TeleOp stay on the same numbers. Original
     * OpModes and V2 Auto keep SHOOTER_P / SHOOTER_F above.
     */
    public static final double V2_TELEOP_SHOOTER_P = 320.0; // 90 before 2026-11-12; 180 looked better on video.
    public static final double V2_TELEOP_SHOOTER_F = 11.9598;

    // ---- Feeding flywheel controller (2026-11-24) -------------------------------------------
    /*
     * Top DECODE teams (RevAmped, Meta^Infinity, Golden Dragons, BAYI RONG ZHEN) recover the flywheel
     * between closely spaced balls with FULL power until it is nearly back to target, then a gentle
     * feedforward + P hold. The hub PIDF (P=180) only reaches full power ~140 RPM below target and
     * eases off from there, so the last ~140 RPM of each recovery was slow. While the gate is open
     * the shooter now runs this controller in software; with the gate closed the hub PIDF is used.
     */
    public static boolean FEED_BOOST_ENABLED = true;
    /**
     * The shooter encoder (28 ticks/rev) reads velocity in ~43 RPM steps, so thresholds must be more
     * than one step or reading jitter at target triggers full power (seen 2026-11-25: ball 1 left
     * ~85 RPM fast after a false boost as the gate opened).
     */
    public static final double SHOOTER_RPM_STEP = 42.9; // One velocity reading step, RPM (measured in run logs).
    /** While feeding, switch to full power once the flywheel is this far below target (RPM). */
    public static double FEED_BOOST_ENTER_RPM = 120.0;
    /** ...and stay at full power until it is within this of target (RPM). */
    public static double FEED_BOOST_EXIT_RPM = 60.0;
    /*
     * Shooting feed speed (2026-11-25): at full transmission power four balls left ~70 ms apart and
     * the single-motor flywheel fell from 3257 to ~2400 RPM, so balls 2-4 went short. Stopping the
     * transmission between balls risks the gate with balls loaded, so instead it feeds at this lower
     * constant power whenever the gate is open, spacing the balls so the flywheel recovers between
     * them. Collecting (gate closed) stays at TRANSMISSION_INDEX_POWER. Tune until all balls fly alike.
     */
    public static double TRANSMISSION_SHOOT_POWER = 0.70; // Team-tuned 2026-11-29 (0.75 on 11-25, 0.5 before).
    /**
     * Brief transmission REVERSAL as the gate opens to shoot, so the packed stack comes off the gate
     * and the servo opens freely (TeleOp V2 and AutoPath). Feeding never starts before it ends.
     * TeleOp V2 tunes both live on gamepad 2 (D-pad up/down time, left/right power); copy them here.
     * Flywheel Tuning's X gate uses the same two values.
     */
    public static final double GATE_RELIEF_MS = 100;
    public static final double GATE_RELIEF_POWER = 1.00; // Team default 2026-12-04 (was 0.30).
    public static final double GATE_RELIEF_MS_STEP = 25, GATE_RELIEF_MAX_MS = 600;
    public static final double GATE_RELIEF_POWER_STEP = 0.05;
    /** Hub velocity PIDF output scale: 32767 = full power (F = 32767 / max ticks per second). */
    static final double HUB_PIDF_FULL_SCALE = 32767.0;

    /** Battery voltage sensors (set by initMechanismsOnly) and the last reading, for Auto's F scaling. */
    private Iterable<com.qualcomm.robotcore.hardware.VoltageSensor> voltageSensors;
    public double batteryVolts = Double.NaN;
    private long lastVoltageNs = Long.MIN_VALUE;
    static final long VOLTAGE_REFRESH_NS = 500_000_000L;
    /** Rewrite the hub F only when it moves more than this fraction (each write is a hub command). */
    static final double F_REWRITE_FRACTION = 0.02;

    /**
     * Auto: every 0.5 s read the lowest battery voltage and scale the hub velocity F from SHOOTER_F (given at
     * SHOOTER_F_REFERENCE_VOLTS), as TeleOp V2 does. The software feeding controller uses the same F.
     */
    void useVoltageSensors(Iterable<com.qualcomm.robotcore.hardware.VoltageSensor> sensors) { voltageSensors = sensors; }

    public void compensateShooterForVoltage(long nowNs) {
        if (voltageSensors == null || shooter == null) return;
        if (lastVoltageNs != Long.MIN_VALUE && nowNs - lastVoltageNs < VOLTAGE_REFRESH_NS) return;
        lastVoltageNs = nowNs;
        double lowest = Double.POSITIVE_INFINITY;
        for (com.qualcomm.robotcore.hardware.VoltageSensor sensor : voltageSensors) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0) lowest = Math.min(lowest, v);
        }
        if (Double.isInfinite(lowest)) return;
        batteryVolts = lowest;
        double f = compensatedShooterF(SHOOTER_F, lowest);
        if (Math.abs(f - shooterHubF) > F_REWRITE_FRACTION * shooterHubF) {
            shooter.setVelocityPIDFCoefficients(shooterHubP, SHOOTER_I, SHOOTER_D, f);
            shooterHubF = f;
        }
    }

    public static double compensatedShooterF(double referenceF, double batteryVolts) {
        if (!Double.isFinite(batteryVolts) || batteryVolts <= 0) return referenceF;
        double volts = Math.max(9.0, Math.min(14.5, batteryVolts));
        return referenceF * SHOOTER_F_REFERENCE_VOLTS / volts;
    }

    // =========================================
    // GATE / INTAKE / TRANSMISSION
    // =========================================

    // Measured on the redesigned gate. Saved recalibration may override this pair.
    public static final double GATE_OPEN = 0.39;
    public static final double GATE_CLOSED = 0.59;
    public static final String GATE_PREFERENCES = "biobuzz_gate_model_v2";
    public static final double GATE_JOG_STEP = 0.002;
    public static final double GATE_CALIBRATION_STEP = 0.01;

    public static final long FEED_TIME_MS = 300;

    public static final double INTAKE_POWER = 1.0;
    public static final double TRANSMISSION_INDEX_POWER = 1.0; // Was 0.6; full power like the intake (2026-11-23).
    public static final double TRANSMISSION_FEED_POWER = 1.0;
    /** RT intake with the gate closed: transmission power once the ball sensor sees a ball. */
    public static final double TRANSMISSION_BALL_SEEN_POWER = 0.5;
    /**
     * Collecting (gate closed, not shooting) in TeleOp V2 (RT held) and AutoPath (COLLECT): intake and
     * transmission powers (team request 2026-12-03; intake back to 1.0 the same day). Shooting, LT
     * eject and the always-on roller keep 1.0. Tune all four with the "Collect Power Tuner" OpMode
     * (Test group), then copy its values here.
     */
    public static final double INTAKE_COLLECT_POWER = 1.0;
    public static final double TRANSMISSION_COLLECT_POWER = 0.7;
    /** Same, once the ball sensor sees a ball (transmission: TRANSMISSION_BALL_SEEN_POWER, 0.5). */
    public static final double INTAKE_BALL_SEEN_POWER = 1.0;

    /** Collecting: the same direction as power, at collectPower, or ballSeenPower once a ball is seen. */
    public static double collectingPower(double power, double collectPower, double ballSeenPower, boolean ballPresent) {
        if (power == 0) return 0;
        return Math.signum(power) * (ballPresent ? ballSeenPower : collectPower);
    }

    // =========================================
    // COLOR SENSOR
    // =========================================

    public static final float COLOR_GAIN = 4;

    // Starting threshold: verify with pollen at the installed sensor position.
    public static final double BALL_PRESENT_CM = 4.0;

    public static final double RED_HUE_ABOVE = 330;
    public static final double RED_HUE_BELOW = 35;

    public static final double YELLOW_HUE_MIN = 50;
    public static final double YELLOW_HUE_MAX = 110;

    public static final double BLUE_HUE_MIN = 190;
    public static final double BLUE_HUE_MAX = 260;

    // =========================================
    // LED
    // =========================================

    // goBILDA RGB Indicator 3118-0808-0002, standard FTC Servo PWM range.
    public static final double LED_OFF = 0.0;
    // 1104 us: just above the light's 1100 us minimum for red (below it is OFF).
    public static final double LED_RED = 0.28;
    public static final double LED_YELLOW = 0.388;
    public static final double LED_GREEN = 0.500;
    public static final double LED_BLUE = 0.611;
    public static final double LED_VIOLET = 0.722;
    public static final double LED_WHITE = 1.0;

    // =========================================
    // LIMELIGHT
    // =========================================

    public static final int LIMELIGHT_PIPELINE = 4;

    public static final int RED_TAG_MIN = 30;
    public static final int RED_TAG_MAX = 37;

    public static final int BLUE_TAG_MIN = 38;
    public static final int BLUE_TAG_MAX = 45;

    public static final long TAG_HOLD_MS = 100;
    public static final long LIMELIGHT_STALE_MS = 250;

    // =========================================
    // HARDWARE
    // =========================================

    public DcMotorEx frontLeft, frontRight, backLeft, backRight;
    public DcMotorEx intake, transmission, turret, shooter;

    public Servo gate, led;
    public GateController gateController;

    public NormalizedColorSensor colorSensor;
    public DistanceSensor ballDistanceSensor;

    // Capital L matches your latest hardware config.
    public Limelight3A Limelight;
    private GoBildaPinpointDriver pinpoint;
    // Pinpoint is CCW-positive; turret encoders and controller angles are CW-positive.
    private double chassisHeadingDegrees = Double.NaN;
    private double chassisTurnRateDegrees = Double.NaN;
    private String headingStatus = "MISSING: configure Pinpoint as pinpoint";

    // =========================================
    // ROBOT STATE
    // =========================================

    public Alliance alliance = lastAlliance;

    public boolean targetVisible;
    public boolean targetFresh;
    public double targetTx = Double.NaN;
    /**
     * One CELL's tag cluster (the cluster of the nearest matching tag) for the camera drift
     * correction: its average tx and one of its tag ids. NaN / -1 when no tag is seen.
     */
    public double clusterTxDeg = Double.NaN;
    public int clusterTagId = -1;
    /** The tag ids that went into clusterTxDeg (empty when none). */
    public int[] clusterTagIds = new int[0];
    /** tx (deg) of each tag in clusterTagIds, same order (AutoPath vision lock fits the cluster center). */
    public double[] clusterTagTx = new double[0];
    private double targetFrameTimestamp;
    private double targetFrameAgeMs;
    // Straight-line camera-to-tag range; NaN means no fresh valid pose.
    public double targetDistanceMeters = Double.NaN;
    public int targetDistanceTagId = -1;
    // Camera position relative to the tag's outward normal, in the tag's X/Z plane.
    public double targetFaceAngleDegrees = Double.NaN;
    public int targetId = -1;

    private boolean tagEverSeen;

    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private Alliance visionAlliance;

    public final TurretGains turretGains = new TurretGains();

    private final TurretAimController turretAim =
            new TurretAimController(
                    TURRET_MIN_DEG,
                    TURRET_MAX_DEG,
                    turretGains
            );

    private String turretAimState = "MANUAL";

    private double turretRequestedPower;
    private double turretAppliedPower;
    private final ElapsedTime turretStallTimer = new ElapsedTime();
    private boolean turretStallPending;
    private boolean turretStalled;
    private int turretMinTicks = TURRET_MIN_TICKS;
    private int turretMaxTicks = TURRET_MAX_TICKS;
    private int turretStartTicks = 0;
    /**
     * Turret encoder reference handed from AutoPath to the next TeleOp in the same power session
     * (the encoder keeps counting between OpModes). Null until AutoPath starts or BACK zeros.
     */
    public static Integer carriedTurretReferenceTicks = null;
    private int turretRecoveryDirection;
    private boolean turretBackingOff;
    private String turretPowerLimit = "none";

    private boolean visionConnected;
    private boolean visionRunning;
    private boolean visionEverConnected;
    private boolean visionResultValid;
    private boolean visionPipelineSwitchOk;

    private long visionResultAgeMs = -1;
    private int visionPipelineIndex = -1;

    private String visionPipelineType = "unknown";

    private int visionRawTagCount;
    private int visionMatchingIds;
    private int visionUsableMatches;

    private String visionTagDetails = "none";
    private String visionDebug = "Waiting for first update";

    public boolean ballPresent;
    public BallColor ballColor = BallColor.NONE;

    public double ballHue;
    public double ballDistanceCm = Double.NaN;

    private final float[] hsv = new float[3];

    public boolean shooterOn = false;

    public BallColor shotColor = BallColor.YELLOW;

    public double rpmTrim = 0.0;
    public double targetRpm = TELEOP_DEFAULT_RPM;

    public boolean gateOpen = false;
    /** Shooter velocity PIDF currently on the hub (the feeding hold reuses it in software). */
    public double shooterHubP = SHOOTER_P, shooterHubF = SHOOTER_F;
    /** Feeding controller state, for telemetry and the run log. */
    public boolean shooterFeedBoost;
    public boolean shooterSoftwareControl;
    public double shooterCommandedPower = Double.NaN;
    public int shotsFired = 0;

    private boolean feedingBall;

    private final ElapsedTime feedTimer = new ElapsedTime();

    // =========================================
    // INITIALIZATION
    // =========================================

    public void init(HardwareMap hw, boolean resetEncoders) {
        configureBulkCaching(hw);

        frontLeft = hw.get(DcMotorEx.class, "frontleft");
        frontRight = hw.get(DcMotorEx.class, "frontright");
        backLeft = hw.get(DcMotorEx.class, "backleft");
        backRight = hw.get(DcMotorEx.class, "backright");

        intake = hw.get(DcMotorEx.class, "intake");
        transmission = hw.get(DcMotorEx.class, "transmission");

        turret = hw.get(DcMotorEx.class, "turret");
        shooter = hw.get(DcMotorEx.class, "shooter");

        // Drivetrain

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx m : new DcMotorEx[] {
                frontLeft, frontRight, backLeft, backRight
        }) {
            m.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            if (resetEncoders) {
                m.setMode(
                        DcMotor.RunMode.STOP_AND_RESET_ENCODER
                );
            }

            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        configureMechanisms(hw, resetEncoders);
    }

    /** Maps only mechanisms; Pedro remains the sole drivetrain controller. */
    public void initMechanismsOnly(HardwareMap hw, boolean resetTurretEncoder) {
        voltageSensors = hw.voltageSensor;
        configureBulkCaching(hw);
        intake = hw.get(DcMotorEx.class, "intake");
        transmission = hw.get(DcMotorEx.class, "transmission");
        turret = hw.get(DcMotorEx.class, "turret");
        shooter = hw.get(DcMotorEx.class, "shooter");
        configureMechanisms(hw, resetTurretEncoder);
    }

    private void configureBulkCaching(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            hub.clearBulkCache(); // Do not inherit a prior OpMode's manual/stale velocity cache.
        }
    }

    protected SharedPreferences gatePreferences(HardwareMap hw) {
        return hw.appContext.getSharedPreferences(GATE_PREFERENCES, Context.MODE_PRIVATE);
    }

    private void configureMechanisms(HardwareMap hw, boolean resetEncoders) {
        // Intake

        // Intake and transmission directions reversed for every OpMode on 2026-11-23.
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Transmission

        transmission.setDirection(DcMotorSimple.Direction.FORWARD);
        transmission.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transmission.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Turret

        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (resetEncoders) {
            turret.setMode(
                    DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );
        }

        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turretStartTicks = turret.getCurrentPosition();

        // Read the existing localizer without resetting the Auto-to-TeleOp heading/pose.
        pinpoint = hw.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        // =====================================
        // SHOOTER: APPLY TUNED PIDF
        // =====================================

        shooter.setPower(0);
        shooter.setDirection(
                DcMotorSimple.Direction.REVERSE // Reversed for every OpMode on 2026-11-23.
        );

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        shooter.setVelocityPIDFCoefficients(
                SHOOTER_P,
                SHOOTER_I,
                SHOOTER_D,
                SHOOTER_F
        );
        shooterHubP = SHOOTER_P;
        shooterHubF = SHOOTER_F;
        shooterSoftwareControl = false;
        shooterFeedBoost = false;

        // =====================================
        // SERVOS / SENSORS
        // =====================================

        gate = hw.get(Servo.class, "torqueservo1");
        gateController = new GateController(gate,
                gatePreferences(hw));
        gateOpen = false;
        // INIT always shuts the gate so no ball can reach the flywheel before a shot is requested.
        if (gateController.calibrated()) gateController.commandSaved(false);
        else gateController.release();
        led = hw.tryGet(Servo.class, "led");
        if (led != null) {
            led.setDirection(Servo.Direction.FORWARD);
            led.scaleRange(0, 1);
            if (led instanceof PwmControl) {
                ((PwmControl) led).setPwmRange(new PwmControl.PwmRange(600, 2400));
            }
        }
        ballPresent = false;
        updateLed();

        colorSensor = hw.tryGet(
                NormalizedColorSensor.class,
                "colorsensor"
        );
        // Preserve compatibility with the previous configuration name.
        if (colorSensor == null) {
            colorSensor = hw.tryGet(NormalizedColorSensor.class, "colorSensor");
        }
        ballDistanceSensor = null;

        if (colorSensor != null) {
            colorSensor.setGain(COLOR_GAIN);

            if (colorSensor instanceof DistanceSensor) {
                ballDistanceSensor = (DistanceSensor) colorSensor;
            }
        }

        Limelight = hw.tryGet(
                Limelight3A.class,
                "Limelight"
        );

        if (Limelight != null) {
            Limelight.setPollRateHz(100);

            visionPipelineSwitchOk =
                    Limelight.pipelineSwitch(LIMELIGHT_PIPELINE);

            Limelight.start();
        }

        alliance = lastAlliance;
    }

    // =========================================
    // SENSORS
    // =========================================

    public void updateSensors() {
        updateHeading();
        updateVision();
        updateBall();
        updateLed();
    }

    /** Reuses Pedro's fresh chassis state (Robot turret convention is clockwise degrees). */
    public void updateMechanismSensors(double clockwiseDegrees, double clockwiseDegreesPerSecond) {
        chassisHeadingDegrees = clockwiseDegrees;
        chassisTurnRateDegrees = clockwiseDegreesPerSecond;
        headingStatus = "PEDRO LOCALIZATION";
        updateVision();
        updateBall();
        updateLed();
    }

    private void updateHeading() {
        chassisHeadingDegrees = Double.NaN;
        chassisTurnRateDegrees = Double.NaN;
        if (TURRET_PINPOINT_HEADING_SCALE == 0.0) {
            headingStatus = "DISABLED";
            return;
        }
        if (pinpoint == null) return;

        pinpoint.update();
        headingStatus = pinpoint.getDeviceStatus().toString();
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return;

        double heading = TURRET_PINPOINT_HEADING_SCALE
                * pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
        double turnRate = TURRET_PINPOINT_HEADING_SCALE
                * pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        if (Double.isFinite(heading) && Double.isFinite(turnRate)) {
            chassisHeadingDegrees = heading;
            chassisTurnRateDegrees = turnRate;
        } else {
            headingStatus = "INVALID HEADING";
        }
    }

    private void updateVision() {

        visionRunning =
                Limelight != null && Limelight.isRunning();

        visionConnected =
                Limelight != null && Limelight.isConnected();

        visionEverConnected |= visionConnected;

        LLResult result =
                Limelight != null
                        ? Limelight.getLatestResult()
                        : null;

        visionResultValid =
                result != null && result.isValid();

        visionResultAgeMs =
                result != null && visionEverConnected
                        ? result.getStaleness()
                        : -1;

        visionPipelineIndex =
                result != null && visionEverConnected
                        ? result.getPipelineIndex()
                        : -1;

        visionPipelineType =
                result != null && visionEverConnected
                        ? result.getPipelineType()
                        : "unknown";

        visionRawTagCount = 0;
        visionMatchingIds = 0;
        visionUsableMatches = 0;

        StringBuilder tags = new StringBuilder();

        targetDistanceMeters = Double.NaN;
        targetDistanceTagId = -1;
        targetFaceAngleDegrees = Double.NaN;
        if (visionAlliance != alliance) {
            turretAim.cancelReturn();
            visionAlliance = alliance;
            tagEverSeen = false;
        }
        double txSum = 0;
        int firstMatchingId = -1;

        if (result != null
                && result.getFiducialResults() != null) {

            for (LLResultTypes.FiducialResult tag :
                    result.getFiducialResults()) {

                visionRawTagCount++;

                if (visionRawTagCount <= 8) {

                    if (tags.length() > 0) {
                        tags.append("; ");
                    }

                    tags.append(tag.getFiducialId())
                            .append(" tx=")
                            .append(String.format(
                                    java.util.Locale.US,
                                    "%.1f",
                                    tag.getTargetXDegrees()
                            ));
                }

                if (isOurHiveTag(tag.getFiducialId())) {

                    visionMatchingIds++;

                    if (Double.isFinite(
                            tag.getTargetXDegrees())) {

                        txSum += tag.getTargetXDegrees();
                        if (firstMatchingId < 0) firstMatchingId = tag.getFiducialId();
                        visionUsableMatches++;
                    }
                }
            }
        }

        if (visionRawTagCount > 8) {
            tags.append("; ...");
        }

        visionTagDetails =
                tags.length() > 0
                        ? tags.toString()
                        : "none";

        visionDebug = visionDiagnosis(
                Limelight != null,
                visionRunning,
                visionConnected,
                visionResultAgeMs,
                visionPipelineIndex,
                visionResultValid,
                visionRawTagCount,
                visionMatchingIds,
                visionUsableMatches
        );

        boolean seenNow = "MATCHING TAG VISIBLE".equals(visionDebug);
        if (seenNow) {
            targetId = firstMatchingId;
            targetTx = txSum / visionUsableMatches;
            targetFrameTimestamp = result.getTimestamp();
            if (!Double.isFinite(targetFrameTimestamp) || targetFrameTimestamp == 0) {
                targetFrameTimestamp = result.getControlHubTimeStamp();
            }
            targetFrameAgeMs = visionResultAgeMs + result.getCaptureLatency()
                    + result.getTargetingLatency() + result.getParseLatency();
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                if (!isOurHiveTag(tag.getFiducialId()) || !Double.isFinite(tag.getTargetXDegrees())) continue;
                Pose3D cameraPose = tag.getTargetPoseCameraSpace();
                if (cameraPose == null) continue;
                Position position = cameraPose.getPosition().toUnit(DistanceUnit.METER);
                double distance = cameraToTagDistanceMeters(position.x, position.y, position.z);
                if (!Double.isFinite(distance)
                        || (Double.isFinite(targetDistanceMeters) && distance >= targetDistanceMeters)) continue;

                targetDistanceMeters = distance;
                targetDistanceTagId = tag.getFiducialId();
                targetFaceAngleDegrees = Double.NaN;
                Pose3D cameraInTagSpace = tag.getCameraPoseTargetSpace();
                if (cameraInTagSpace != null) {
                    Position cameraPosition = cameraInTagSpace.getPosition().toUnit(DistanceUnit.METER);
                    targetFaceAngleDegrees = tagFaceAngleDegrees(cameraPosition.x, cameraPosition.z);
                }
            }

            // Average tx over just the nearest tag's cluster (4 tags per CELL: ids 30-33, 34-37, ...).
            int clusterId = targetDistanceTagId >= 0 ? targetDistanceTagId : firstMatchingId;
            double clusterSum = 0;
            int clusterCount = 0;
            int[] clusterIds = new int[result.getFiducialResults().size()];
            double[] clusterTx = new double[clusterIds.length];
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (!isOurHiveTag(id) || !Double.isFinite(tag.getTargetXDegrees())) continue;
                if ((id - 30) / 4 != (clusterId - 30) / 4) continue;
                clusterSum += tag.getTargetXDegrees();
                clusterIds[clusterCount] = id;
                clusterTx[clusterCount] = tag.getTargetXDegrees();
                clusterCount++;
            }
            clusterTagIds = java.util.Arrays.copyOf(clusterIds, clusterCount);
            clusterTagTx = java.util.Arrays.copyOf(clusterTx, clusterCount);
            clusterTagId = clusterCount > 0 ? clusterId : -1;
            clusterTxDeg = clusterCount > 0 ? clusterSum / clusterCount : Double.NaN;

            tagEverSeen = true;
            sinceTagSeen.reset();
        } else {
            // A retained TX must not look like a live measurement (or authorize a shot).
            targetTx = Double.NaN;
            clusterTxDeg = Double.NaN;
            clusterTagId = -1;
            clusterTagIds = new int[0];
            clusterTagTx = new double[0];
        }

        targetFresh = seenNow;

        targetVisible = seenNow ||
                (
                        visionConnected
                                && visionRunning
                                && visionPipelineIndex == LIMELIGHT_PIPELINE
                                && tagEverSeen
                                && sinceTagSeen.milliseconds() < TAG_HOLD_MS
                );

        if (!targetVisible) {
            targetId = -1;
        }
    }

    static String visionDiagnosis(
            boolean configured,
            boolean running,
            boolean connected,
            long ageMs,
            int pipeline,
            boolean valid,
            int rawTags,
            int matchingIds,
            int usableMatches
    ) {

        if (!configured) {
            return "MISSING: hardware config name must be Limelight";
        }

        if (!running) {
            return "POLLING NOT RUNNING / STARTING";
        }

        if (!connected) {
            return "NO CAMERA UPDATES: check USB/power/config";
        }

        if (ageMs < 0) return "NO RESULT RECEIVED";

        if (ageMs >= LIMELIGHT_STALE_MS) {
            return "STALE RESULT: not used for aiming";
        }

        if (pipeline != LIMELIGHT_PIPELINE) {
            return "WRONG PIPELINE: expected " + LIMELIGHT_PIPELINE;
        }

        if (rawTags == 0) {
            return "NO APRILTAGS: check pipeline and camera view";
        }

        if (!valid) {
            return "TAGS REPORTED BUT RESULT INVALID";
        }

        if (matchingIds == 0) {
            return "TAGS SEEN BUT FILTERED OUT: check alliance / tag IDs";
        }

        if (usableMatches == 0) {
            return "MATCHING TAG OFFSET INVALID";
        }

        return "MATCHING TAG VISIBLE";
    }

    static double cameraToTagDistanceMeters(double x, double y, double z) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            return Double.NaN;
        }
        double distance = Math.hypot(Math.hypot(x, y), z);
        // The SDK returns an all-zero pose when the pipeline has no pose data.
        return Double.isFinite(distance) && distance > 0 ? distance : Double.NaN;
    }

    static double tagFaceAngleDegrees(double sideMeters, double tagSpaceZ) {
        // This camera's t6c_ts reports a camera in front of a visible tag at negative Z.
        // Use -Z as front-face depth; do not reject valid negative-Z camera poses.
        double frontDepthMeters = -tagSpaceZ;
        if (!Double.isFinite(sideMeters) || !Double.isFinite(frontDepthMeters)
                || frontDepthMeters <= 0) {
            return Double.NaN;
        }
        return Math.toDegrees(Math.atan2(sideMeters, frontDepthMeters));
    }

    public void addVisionTelemetry(Telemetry telemetry) {
        if (Double.isFinite(targetFaceAngleDegrees)) {
            telemetry.addData("LL tag face angle", "ID %d: %+.1f deg (0=straight on, +=right, -=left)",
                    targetDistanceTagId, targetFaceAngleDegrees);
        } else {
            telemetry.addData("LL tag face angle", "unavailable (no fresh front-face pose)");
        }

        if (Double.isFinite(targetDistanceMeters)) {
            telemetry.addData("LL tag distance", "ID %d: %.2f m / %.1f in (nearest matching tag)",
                    targetDistanceTagId, targetDistanceMeters, targetDistanceMeters / 0.0254);
        } else {
            telemetry.addData("LL tag distance", "unavailable (no fresh matching tag pose)");
        }


        telemetry.addData("Robot code", CODE_VERSION);

        telemetry.addData(
                "Limelight",
                "configured=%s connected=%s polling=%s",
                Limelight != null,
                visionConnected,
                visionRunning
        );

        telemetry.addData(
                "LL pipeline",
                "requested=%d actual=%d type=%s switch=%s",
                LIMELIGHT_PIPELINE,
                visionPipelineIndex,
                visionPipelineType,
                visionPipelineSwitchOk
        );

        telemetry.addData(
                "LL result",
                "valid=%s age=%d ms",
                visionResultValid,
                visionResultAgeMs
        );

        telemetry.addData(
                "Raw tags",
                "%d: %s",
                visionRawTagCount,
                visionTagDetails
        );

        telemetry.addData(
                "Vision debug",
                visionDebug
        );

        telemetry.addData(
                "Aim filter",
                "%s matching=%d usable=%d",
                alliance,
                visionMatchingIds,
                visionUsableMatches
        );

        telemetry.addData(
                "Turret command",
                "%s requested=%+.2f applied=%+.2f limit=%s",
                turretAimState,
                turretRequestedPower,
                turretAppliedPower,
                turretPowerLimit
        );
        telemetry.addData("Turret encoder", "%d ticks (soft limits %d to %d)",
                turret.getCurrentPosition(), turretMinTicks, turretMaxTicks);
        telemetry.addData("Heading compensation", "%s; CW heading=%.1f rate=%.1f deg/s",
                headingStatus, chassisHeadingDegrees, chassisTurnRateDegrees);
        telemetry.addData("Aim target", aimTargetLabel());
        telemetry.addData("Aim gains", "P=%.4f I=0 D=%.5f kS=%.3f kV=%.6f DB=%.2f deg",
                turretGains.p, turretGains.d, turretGains.kS, turretGains.kV, turretGains.deadbandDeg);
        telemetry.addData("Aim terms", "P=%+.3f D=%+.3f velocity FF=%+.3f static=%+.3f settled=%s",
                turretAim.pTerm, turretAim.dTerm, turretAim.velocityTerm, turretAim.staticTerm,
                turretAim.settled);
        telemetry.addData("Aim error/rate", "%.2f deg / %.1f deg/s",
                turretAimErrorDegrees(), turret.getVelocity() / TURRET_TICKS_PER_DEG);
        if (Double.isFinite(turretAim.lastTargetAngle)) {
            telemetry.addData("Turret aim goal", "%.1f deg; observation age=%.0f ms",
                    turretAim.lastTargetAngle, turretAim.observationAgeMs());
        } else {
            telemetry.addData("Turret aim goal", "no observation");
        }
    }

    private boolean isOurHiveTag(int id) {

        if (TURRET_AIM_TAG_ID >= 0
                && id != TURRET_AIM_TAG_ID) {
            return false;
        }

        if (alliance == Alliance.RED) {
            return id >= RED_TAG_MIN && id <= RED_TAG_MAX;
        }

        return id >= BLUE_TAG_MIN && id <= BLUE_TAG_MAX;
    }

    private void updateBall() {

        ballDistanceCm = Double.NaN;
        if (colorSensor == null) {
            ballPresent = false;
            ballColor = BallColor.NONE;
            return;
        }

        Color.colorToHSV(
                colorSensor.getNormalizedColors().toColor(),
                hsv
        );

        ballHue = hsv[0];

        BallColor hueColor;

        if (ballHue >= RED_HUE_ABOVE
                || ballHue <= RED_HUE_BELOW) {

            hueColor = BallColor.RED;

        } else if (
                ballHue >= YELLOW_HUE_MIN
                        && ballHue <= YELLOW_HUE_MAX
        ) {

            hueColor = BallColor.YELLOW;

        } else if (
                ballHue >= BLUE_HUE_MIN
                        && ballHue <= BLUE_HUE_MAX
        ) {

            hueColor = BallColor.BLUE;

        } else {

            hueColor = BallColor.NONE;
        }

        if (ballDistanceSensor != null) {

            ballDistanceCm =
                    ballDistanceSensor.getDistance(DistanceUnit.CM);

            ballPresent =
                    Double.isFinite(ballDistanceCm)
                            && ballDistanceCm > 0
                            && ballDistanceCm < BALL_PRESENT_CM;

        } else {

            ballPresent = hueColor != BallColor.NONE;
        }

        ballColor = ballPresent
                ? hueColor
                : BallColor.NONE;
    }

    // =========================================
    // DRIVING
    // =========================================

    public void drive(
            double forward,
            double strafe,
            double turn
    ) {

        strafe *= STRAFE_MULTIPLIER;

        double fl = -1.0 * (forward + strafe + turn);
        double fr = forward - strafe - turn;

        double bl = -1.0 * (forward - strafe + turn);
        double br = forward + strafe - turn;

        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    // =========================================
    // TURRET
    // =========================================

    /*public double turretDegrees() {

        return turret.getCurrentPosition()
                / TURRET_TICKS_PER_DEG;
    }*/
    public double turretDegrees() {
        return (turret.getCurrentPosition() - turretStartTicks)
                / TURRET_TICKS_PER_DEG;
    }

    public void aimTurret(
            boolean autoAim,
            double manualPower
    ) {

        double power;

        if (autoAim && (Limelight != null || Double.isFinite(chassisHeadingDegrees))) {

            power = turretAim.update(
                    turretDegrees(),
                    targetFresh,
                    (targetTx - TURRET_AIM_OFFSET_DEG) * TURRET_VISION_POWER_SIGN,
                    targetFrameTimestamp,
                    visionConnected && visionRunning && visionPipelineIndex == LIMELIGHT_PIPELINE,
                    chassisHeadingDegrees,
                    chassisTurnRateDegrees,
                    turret.getVelocity() / TURRET_TICKS_PER_DEG,
                    targetFrameAgeMs
            );
            turretAimState = turretAim.state;
        } else {
            turretAim.cancelReturn();

            turretAimState = autoAim
                    ? "NO CAMERA"
                    : "MANUAL";

            power = manualPower;
        }

        setTurretPower(power);
    }

    public void turretToAngle(double degrees) {

        turretAim.cancelReturn();

        turretAimState = "CENTER / POSITION";

        double error =
                Range.clip(
                        degrees,
                        turretAim.minDeg,
                        turretAim.maxDeg
                ) - turretDegrees();

        double power =
                Math.abs(error) < TURRET_DEADBAND_DEG
                        ? 0
                        : TURRET_KP * error
                        + Math.copySign(TURRET_KS, error);

        setTurretPower(power);
    }

    /** Current soft limits in turret degrees; snag recovery may shrink them during an OpMode. */
    public double turretMinDegrees() {
        return turretMinTicks / TURRET_TICKS_PER_DEG;
    }

    public double turretMaxDegrees() {
        return turretMaxTicks / TURRET_TICKS_PER_DEG;
    }

    public boolean turretRecovering() {
        //return turretRecoveryDirection != 0;
        return false;
    }

    public String turretPowerLimit() {
        return turretPowerLimit;
    }

    public double turretAppliedPower() {
        return turretAppliedPower;
    }

    /** Applies soft limits, stall detection and snag recovery. Public so V2 controllers reuse it. */
    public void setTurretPower(double power) {
        turretRequestedPower = Double.isFinite(power) ? power : 0;

        if (!Double.isFinite(power)) power = 0;

        power = Range.clip(power, -TURRET_MAX_POWER, TURRET_MAX_POWER);

        int ticks = turret.getCurrentPosition() - turretStartTicks;

        turretPowerLimit = "none";

        if (ticks >= TURRET_MAX_TICKS && power > 0) {
            power = 0;
            turretPowerLimit = "RIGHT ENCODER LIMIT";
        } else if (ticks <= TURRET_MIN_TICKS && power < 0) {
            power = 0;
            turretPowerLimit = "LEFT ENCODER LIMIT";
        }

        turretAppliedPower = power;
        turret.setPower(power);
    }

    /*private boolean beginTurretRecovery(int ticks, double stalledPower) {
        int newMin = stalledPower < 0 ? Math.max(turretMinTicks, ticks + TURRET_SNAG_CLEARANCE_TICKS)
                : turretMinTicks;
        int newMax = stalledPower > 0 ? Math.min(turretMaxTicks, ticks - TURRET_SNAG_CLEARANCE_TICKS)
                : turretMaxTicks;
        if (newMax - newMin <= TURRET_SNAG_CLEARANCE_TICKS) return false;

        turretMinTicks = newMin;
        turretMaxTicks = newMax;
        turretAim.minDeg = newMin / TURRET_TICKS_PER_DEG;
        turretAim.maxDeg = newMax / TURRET_TICKS_PER_DEG;
        turretAim.cancelReturn();
        turretRecoveryDirection = stalledPower > 0 ? -1 : 1;
        turretBackingOff = true;
        turretAimState = "SNAG BACKOFF";
        return true;
    }

    private double turretRecoveryPower(int ticks) {
        boolean movingRight = turretRecoveryDirection > 0;
        if (turretBackingOff && (movingRight ? ticks >= turretMinTicks : ticks <= turretMaxTicks)) {
            turretBackingOff = false;
            turretStallPending = false;
        }
        if (movingRight ? ticks >= turretMaxTicks : ticks <= turretMinTicks) {
            turretRecoveryDirection = 0;
            turretAim.cancelReturn();
            turretAimState = "SNAG RECOVERY COMPLETE";
            return 0;
        }
        turretAimState = turretBackingOff ? "SNAG BACKOFF" : "SNAG RECOVERY SWEEP";
        return turretRecoveryDirection * (turretBackingOff ? TURRET_SNAG_BACKOFF_POWER : TURRET_SEARCH_POWER);
    }*/

    public boolean isTurretStalled() {
        //return turretStalled;
        return false;
    }

    public void zeroTurret() {
        // Preserve the encoder reference for limits learned during this OpMode.
        if (turretStalled || turretMinTicks != TURRET_MIN_TICKS || turretMaxTicks != TURRET_MAX_TICKS) return;

        turretAim.cancelReturn();
        turret.setPower(0);

        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
        // The encoder now reads 0 here, so angles are measured from this zero, not the INIT position.
        turretStartTicks = 0;
        carriedTurretReferenceTicks = 0; // Later OpModes in this power session share this zero.
    }

    /** Encoder count that reads as turret angle 0 (the INIT position, or 0 after zeroTurret). */
    public int turretReferenceTicks() {
        return turretStartTicks;
    }

    /** AutoPath START: hand this turret zero to the TeleOp that follows. */
    public void carryTurretReference() {
        carriedTurretReferenceTicks = turretStartTicks;
    }

    /** TeleOp INIT: use AutoPath's turret zero instead of the INIT position, if there is one. */
    public boolean adoptCarriedTurretReference() {
        if (carriedTurretReferenceTicks == null) return false;
        turretStartTicks = carriedTurretReferenceTicks;
        return true;
    }

    public boolean aimedAtTarget() {

        return !turretStalled
                && turretRecoveryDirection == 0
                && !turretAim.returning
                && targetVisible
                && Math.abs(
                targetTx - TURRET_AIM_OFFSET_DEG
        ) < AIM_TOLERANCE_DEG;
    }

    public String turretAimState() {
        return turretAimState;
    }

    public String aimTargetLabel() {

        return TURRET_AIM_TAG_ID >= 0
                ? "TAG " + TURRET_AIM_TAG_ID
                : "GROUP MEAN (" + visionUsableMatches + " tags)";
    }

    /** Raw Limelight tag list ("id tx=..; ..") for logs. */
    public String visionTagDetails() {
        return visionTagDetails;
    }

    /** Last power the aim controller (or manual) asked the turret for, before limits. */
    public double turretRequestedPower() {
        return turretRequestedPower;
    }

    public double turretAimErrorDegrees() {
        return turretAim.lastTargetAngle - turretDegrees();
    }

    /**
     * Autonomous: sweep for the HIVE whenever no tag has been seen for TURRET_REACQUIRE_MS,
     * instead of holding the old field bearing (which points the wrong way after the robot moves
     * across the field). TeleOp leaves this off and keeps the field hold.
     */
    public void setTurretSearchWhenTagLost(boolean search) {
        turretAim.searchWhenTagLost = search;
    }

    /**
     * Autonomous: the turret angle odometry predicts for the HIVE (NaN = none, sweep as before).
     * While no tag is in view the turret turns there instead of sweeping. It falls back to a sweep
     * only when searchIfNotSeen (stopped to shoot) and no tag appears within
     * TURRET_PRE_AIM_SEARCH_AFTER_MS of reaching the predicted angle.
     */
    public void setTurretPreAim(double turretDegrees, boolean searchIfNotSeen) {
        turretAim.preAimAngle = turretDegrees;
        turretAim.preAimMaySearch = searchIfNotSeen;
    }

    /** Measured turret speed, degrees per second clockwise. */
    public double turretVelocityDegPerSec() {
        return turret == null ? Double.NaN : turret.getVelocity() / TURRET_TICKS_PER_DEG;
    }

    /** Age of the current Limelight result (capture + pipeline + USB), milliseconds. */
    /** Camera frame timestamp of the last tag sighting (changes once per new frame). */
    public double targetFrameTimestamp() {
        return targetFrameTimestamp;
    }

    public double targetFrameAgeMs() {
        return targetFrameAgeMs;
    }

    /** Turret-frame offset to the current tag, degrees clockwise (the aim controller's error), or NaN. */
    public double visionErrorDegrees() {
        return (targetTx - TURRET_AIM_OFFSET_DEG) * TURRET_VISION_POWER_SIGN;
    }

    /**
     * Field position of the HIVE from one sighting: robot pose (inches, heading in clockwise
     * degrees), turret angle, the tag's turret-frame offset and its distance. Returns {x, y} or NaNs.
     */
    public static double[] hiveFieldPoint(double xIn, double yIn, double headingCwDeg, double turretDeg,
                                          double visionErrorDeg, double distanceIn) {
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingCwDeg)
                || !Double.isFinite(turretDeg) || !Double.isFinite(visionErrorDeg)
                || !Double.isFinite(distanceIn) || distanceIn <= 0) {
            return new double[] {Double.NaN, Double.NaN};
        }
        // Field bearing (CCW) = chassis heading (CCW) minus the clockwise turret angle to the tag.
        double bearing = Math.toRadians(-headingCwDeg - (turretDeg + visionErrorDeg));
        return new double[] {xIn + distanceIn * Math.cos(bearing), yIn + distanceIn * Math.sin(bearing)};
    }

    /** Clockwise turret angle that points at a field position from a pose (heading clockwise degrees). */
    public static double turretDegreesToward(double xIn, double yIn, double headingCwDeg,
                                             double targetX, double targetY) {
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingCwDeg)
                || !Double.isFinite(targetX) || !Double.isFinite(targetY)
                || Math.hypot(targetX - xIn, targetY - yIn) < 1e-6) {
            return Double.NaN;
        }
        return -headingCwDeg - Math.toDegrees(Math.atan2(targetY - yIn, targetX - xIn));
    }

    public void resetTurretAim() {
        turretAim.cancelReturn();
    }

    /** Mutable per-OpMode gains; tuning does not persist or change competition defaults. */
    public static final class TurretGains {
        public double p = TURRET_KP;
        public double d = TURRET_KD;
        public double kS = TURRET_KS;
        public double kV = TURRET_KV;
        public double deadbandDeg = TURRET_DEADBAND_DEG;

        public void reset() {
            p = TURRET_KP;
            d = TURRET_KD;
            kS = TURRET_KS;
            kV = TURRET_KV;
            deadbandDeg = TURRET_DEADBAND_DEG;
        }

        public void quietStart() {
            reset();
            p = 0.012;
            kS = 0.020;
            deadbandDeg = 1.5;
        }
    }

    // =========================================
    // TURRET AIM CONTROLLER
    // =========================================

    static final class TurretAimController {

        /**
         * Autonomous only: track a tag while it was seen within TURRET_REACQUIRE_MS, otherwise sweep.
         * A held field bearing goes stale once the robot drives to a different shooting spot.
         */
        boolean searchWhenTagLost;
        /** Autonomous: odometry-predicted HIVE angle used instead of a sweep (NaN = none). */
        double preAimAngle = Double.NaN;
        /** Allow the sweep fallback once the prediction has shown no tag (only while stopped). */
        boolean preAimMaySearch;
        private double preAimArrivedMs = Double.NaN;
        private double preAimArrivedAngle = Double.NaN;

        private double minDeg;
        private double maxDeg;
        private final DoubleSupplier clockMs;
        private final TurretGains gains;
        private int searchDirection = 1;
        private boolean returning;
        private double lastFrameTimestamp = Double.NaN;
        private double lastTargetAngle = Double.NaN;
        private double lastHeading = Double.NaN;
        private double lastObservationMs = Double.NEGATIVE_INFINITY;
        private String state = "SEARCH RIGHT";
        private boolean settled;
        private double pTerm;
        private double dTerm;
        private double velocityTerm;
        private double staticTerm;

        TurretAimController(double minDeg, double maxDeg) {
            this(minDeg, maxDeg, new TurretGains());
        }

        TurretAimController(double minDeg, double maxDeg, TurretGains gains) {
            this(minDeg, maxDeg, () -> System.nanoTime() / 1e6, gains);
        }

        TurretAimController(double minDeg, double maxDeg, DoubleSupplier clockMs) {
            this(minDeg, maxDeg, clockMs, new TurretGains());
        }

        TurretAimController(double minDeg, double maxDeg, DoubleSupplier clockMs, TurretGains gains) {
            double span = maxDeg - minDeg;
            if (!Double.isFinite(minDeg) || !Double.isFinite(maxDeg)
                    || !Double.isFinite(span) || minDeg > 0 || maxDeg < 0
                    || span <= 2 * (TURRET_RETURN_MARGIN_DEG + TURRET_RETURN_TOLERANCE_DEG)) {
                throw new IllegalArgumentException("Invalid turret range");
            }
            // Keep encoder angles unwrapped: the measured mechanism has more than 360 deg travel.
            this.minDeg = minDeg;
            this.maxDeg = maxDeg;
            this.clockMs = clockMs;
            this.gains = gains;
        }

        double update(double angle, boolean visible, double error, double frameTimestamp,
                      boolean cameraUsable, double heading, double turnRate,
                      double turretVelocity, double frameAgeMs) {
            pTerm = dTerm = velocityTerm = staticTerm = 0;
            if (!Double.isFinite(angle)
                    || (visible && (!Double.isFinite(error) || !Double.isFinite(frameTimestamp)
                    || !Double.isFinite(frameAgeMs) || frameAgeMs < 0))) {
                cancelReturn();
                state = "INVALID READING";
                return 0;
            }

            double nowMs = clockMs.getAsDouble();
            boolean headingAvailable = Double.isFinite(heading);
            if (headingAvailable && !Double.isFinite(lastTargetAngle) && !searchWhenTagLost) {
                // With no tag observation yet, hold the direction the turret starts at.
                lastTargetAngle = angle;
            }
            if (headingAvailable && Double.isFinite(lastHeading)
                    && Double.isFinite(lastTargetAngle)) {
                // Subtract chassis rotation even when there is no new camera frame.
                double delta = heading - lastHeading;
                delta -= 360.0 * Math.floor((delta + 180.0) / 360.0);
                lastTargetAngle -= delta;
            }
            lastHeading = headingAvailable ? heading : Double.NaN;
            double rate = headingAvailable && Double.isFinite(turnRate) ? turnRate : 0;

            // A camera frame is one observation, regardless of how often the USB result is read.
            if (cameraUsable && visible && frameAgeMs < LIMELIGHT_STALE_MS
                    && frameTimestamp != lastFrameTimestamp) {
                lastFrameTimestamp = frameTimestamp;
                double velocity = Double.isFinite(turretVelocity) ? turretVelocity : 0;
                // First-order capture-time correction for motion during camera/USB latency.
                lastTargetAngle = angle + error - (velocity + rate) * frameAgeMs / 1000.0;
                lastObservationMs = nowMs - frameAgeMs;
                if (Math.abs(error) >= gains.deadbandDeg) {
                    searchDirection = error > 0 ? 1 : -1;
                }
            }

            returning = false;
            // An out-of-range encoder reading gets a short inward recovery, not a full-range sweep.
            if (angle < minDeg || angle > maxDeg) {
                double goal = angle < minDeg
                        ? minDeg + TURRET_RETURN_MARGIN_DEG : maxDeg - TURRET_RETURN_MARGIN_DEG;
                state = angle < minDeg ? "LIMIT RECOVERY RIGHT" : "LIMIT RECOVERY LEFT";
                returning = true;
                return limited(angle, positionPower(goal - angle, 0, TURRET_RETURN_MAX_POWER));
            }

            double goal = nearestReachableAngle(lastTargetAngle, angle);
            boolean recentObservation = cameraUsable
                    && nowMs - lastObservationMs < TURRET_REACQUIRE_MS;
            boolean fieldHold = headingAvailable && !searchWhenTagLost;
            if (fieldHold || (recentObservation && Double.isFinite(goal))) {
                preAimArrivedMs = preAimArrivedAngle = Double.NaN; // A sighting restarts any pre-aim wait.
                boolean atFieldHoldLimit = !Double.isFinite(goal);
                if (atFieldHoldLimit) {
                    // Keep the field target so it can be recovered when chassis rotation allows it.
                    double nearestEquivalent = lastTargetAngle
                            + 360.0 * Math.rint((angle - lastTargetAngle) / 360.0);
                    goal = Math.max(minDeg, Math.min(maxDeg, nearestEquivalent));
                } else {
                    lastTargetAngle = goal;
                }
                double trackingError = goal - angle;
                // A full turn may be needed to unwind near a cable limit. Never wrap the encoder.
                returning = Math.abs(trackingError) > 180;
                state = returning ? (trackingError > 0 ? "UNWIND RIGHT" : "UNWIND LEFT")
                        : atFieldHoldLimit ? "FIELD HOLD LIMIT"
                        : visible ? "TRACK" : recentObservation ? "REACQUIRE LAST TAG" : "FIELD HOLD";
                double feedforward = Math.abs(rate) >= TURRET_ROTATION_DEADBAND_DEG_S
                        ? -rate * gains.kV : 0;
                double velocity = Double.isFinite(turretVelocity) ? turretVelocity : 0;
                boolean moving = Math.abs(rate) >= TURRET_ROTATION_DEADBAND_DEG_S
                        || Math.abs(velocity) >= 5.0;
                // Enter hold inside DB; resume above DB+0.5 deg to avoid noise-driven kick reversals.
                if (moving || Math.abs(trackingError) >= gains.deadbandDeg + 0.5) settled = false;
                else if (Math.abs(trackingError) < gains.deadbandDeg) settled = true;
                if (settled) return 0;
                // D uses measured field angular velocity, avoiding derivative kicks from tag noise.
                double damping = returning ? 0 : gains.d * (-rate - velocity);
                // Autonomous: slew at pre-aim speed while far off a tag that just came into view
                // (the gentle tracking cap made the 2nd-volley turn slow); gentle again when close.
                double trackMax = searchWhenTagLost && Math.abs(trackingError) > TURRET_FAST_TRACK_ERROR_DEG
                        ? Math.max(TURRET_TRACK_MAX_POWER, TURRET_PRE_AIM_MAX_POWER) : TURRET_TRACK_MAX_POWER;
                return limited(angle, positionPower(trackingError, damping,
                        returning ? 0 : feedforward,
                        returning ? TURRET_RETURN_MAX_POWER : trackMax));
            }

            // Autonomous with an odometry prediction: turn to where the HIVE should be instead of
            // sweeping from wherever the turret happens to be when the robot arrives.
            double preAimGoal = searchWhenTagLost ? nearestReachableAngle(preAimAngle, angle) : Double.NaN;
            if (Double.isFinite(preAimGoal)) {
                double preAimError = preAimGoal - angle;
                boolean moved = Double.isFinite(preAimArrivedAngle)
                        && Math.abs(preAimGoal - preAimArrivedAngle) > TURRET_PRE_AIM_MOVED_DEG;
                if (moved) preAimArrivedMs = preAimArrivedAngle = Double.NaN;
                if (Math.abs(preAimError) <= TURRET_PRE_AIM_ARRIVED_DEG && Double.isNaN(preAimArrivedMs)) {
                    preAimArrivedMs = nowMs;
                    preAimArrivedAngle = preAimGoal;
                }
                boolean predictionEmpty = preAimMaySearch && Double.isFinite(preAimArrivedMs)
                        && nowMs - preAimArrivedMs >= TURRET_PRE_AIM_SEARCH_AFTER_MS;
                if (!predictionEmpty) {
                    returning = Math.abs(preAimError) > 180;
                    state = returning ? (preAimError > 0 ? "UNWIND RIGHT" : "UNWIND LEFT") : "PRE-AIM";
                    settled = false;
                    // The predicted angle moves opposite to the chassis turn: feed that forward so
                    // the turret keeps up while the robot spins between shooting spots.
                    double preAimFeedforward = Math.abs(rate) >= TURRET_ROTATION_DEADBAND_DEG_S
                            ? -rate * gains.kV : 0;
                    if (Math.abs(preAimError) < gains.deadbandDeg && preAimFeedforward == 0) return 0;
                    return limited(angle, positionPower(preAimError, preAimFeedforward,
                            TURRET_PRE_AIM_MAX_POWER));
                }
            }

            // Without heading (or in autonomous once the tag is lost), search for the HIVE.
            // Reverse near either endpoint instead of latching a return to the far endpoint.
            if (angle >= maxDeg - TURRET_RETURN_MARGIN_DEG) searchDirection = -1;
            if (angle <= minDeg + TURRET_RETURN_MARGIN_DEG) searchDirection = 1;
            settled = false;
            state = searchDirection > 0 ? "SEARCH RIGHT" : "SEARCH LEFT";
            return limited(angle, searchDirection * TURRET_SEARCH_POWER);
        }

        private double nearestReachableAngle(double desired, double current) {
            if (!Double.isFinite(desired)) return Double.NaN;
            double firstTurn = Math.ceil((minDeg - desired) / 360.0);
            double lastTurn = Math.floor((maxDeg - desired) / 360.0);
            if (firstTurn > lastTurn) return Double.NaN;
            double nearestTurn = Math.rint((current - desired) / 360.0);
            nearestTurn = Math.max(firstTurn, Math.min(lastTurn, nearestTurn));
            return desired + nearestTurn * 360.0;
        }

        double observationAgeMs() {
            return clockMs.getAsDouble() - lastObservationMs;
        }

        void cancelReturn() {
            returning = false;
            lastFrameTimestamp = Double.NaN;
            lastTargetAngle = Double.NaN;
            lastHeading = Double.NaN;
            lastObservationMs = Double.NEGATIVE_INFINITY;
            preAimArrivedMs = preAimArrivedAngle = Double.NaN;
            settled = false;
            pTerm = dTerm = velocityTerm = staticTerm = 0;
        }

        private double positionPower(double error, double feedforward, double maxPower) {
            return positionPower(error, 0, feedforward, maxPower);
        }

        private double positionPower(double error, double damping, double feedforward, double maxPower) {
            pTerm = Math.abs(error) < gains.deadbandDeg ? 0 : gains.p * error;
            dTerm = damping;
            velocityTerm = feedforward;
            double power = pTerm + dTerm + velocityTerm;
            staticTerm = power == 0 ? 0 : Math.copySign(gains.kS, power);
            power += staticTerm;
            return Math.max(-maxPower, Math.min(maxPower, power));
        }

        private double limited(double angle, double power) {
            if (!Double.isFinite(power) || (angle >= maxDeg && power > 0)
                    || (angle <= minDeg && power < 0)) return 0;
            return Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, power));
        }
    }

    // =========================================
    // SHOOTER
    // =========================================

    /** Independent copy for tuning/test presets, so the shared shot table cannot be mutated. */
    public static double[] shooterCalibrationRpms() {
        return SHOOTER_DISTANCE_RPM.clone();
    }

    /** Interpolate measured camera-to-AprilTag distances; clamp beyond the measured range. */
    public static double rpmForDistance(double meters) {
        if (!Double.isFinite(meters) || meters <= 0) return TELEOP_DEFAULT_RPM;
        if (meters <= SHOOTER_DISTANCE_METERS[0]) return SHOOTER_DISTANCE_RPM[0];
        for (int i = 1; i < SHOOTER_DISTANCE_METERS.length; i++) {
            if (meters <= SHOOTER_DISTANCE_METERS[i]) {
                double fraction = (meters - SHOOTER_DISTANCE_METERS[i - 1])
                        / (SHOOTER_DISTANCE_METERS[i] - SHOOTER_DISTANCE_METERS[i - 1]);
                return SHOOTER_DISTANCE_RPM[i - 1]
                        + fraction * (SHOOTER_DISTANCE_RPM[i] - SHOOTER_DISTANCE_RPM[i - 1]);
            }
        }
        return SHOOTER_DISTANCE_RPM[SHOOTER_DISTANCE_RPM.length - 1];
    }

    public double distanceBasedShooterRpm() {
        // targetVisible can outlive the latest detection during the short aim hold.
        return rpmForDistance(targetFresh ? targetDistanceMeters : Double.NaN);
    }

    public static double rpmFor(BallColor color) {

        switch (color) {
            case RED:
                return RPM_RED;

            case BLUE:
                return RPM_BLUE;

            default:
                return RPM_YELLOW;
        }
    }

    public void updateShooter() {

        if (!gateOpen && ballColor != BallColor.NONE) {
            shotColor = ballColor;
        }

        updateShooter(distanceBasedShooterRpm());
    }

    /** TeleOp supplies a distance-based base RPM; keep motor output/readiness on one target. */
    public void updateShooter(double baseRpm) {
        targetRpm = baseRpm;

        if (shooterOn) {

            if (FEED_BOOST_ENABLED && gateOpen) {
                driveFeedingShooter(targetRpm + rpmTrim);
            } else {
                useHubShooterControl();
                setShooterRpm(targetRpm + rpmTrim);
            }

        } else {

            shooterFeedBoost = false;
            shooterCommandedPower = 0;
            shooter.setPower(0);
        }
    }

    /**
     * Gate open: full power while the flywheel is well below target (FEED_BOOST_ENTER_RPM, held
     * until within FEED_BOOST_EXIT_RPM), otherwise the hub's own F + P law computed here, so the
     * hold between shots matches the hub PIDF exactly.
     */
    private void driveFeedingShooter(double rpm) {
        double measured = shooterRpm();
        if (!shooterSoftwareControl) feedSamples = 0; // Fresh slope history for each gate opening.
        shooterRpmSlope = recordFeedSample(System.nanoTime() / 1e6, measured);
        double error = rpm - measured;
        if (!Double.isFinite(error)) error = 0;
        double controlError = feedControlError(error, shooterRpmSlope);
        if (!shooterFeedBoost && controlError > FEED_BOOST_ENTER_RPM) shooterFeedBoost = true;
        else if (shooterFeedBoost && controlError < FEED_BOOST_EXIT_RPM) shooterFeedBoost = false;
        shooterCommandedPower = feedingShooterPower(rpm, controlError, shooterFeedBoost, shooterHubP, shooterHubF);
        if (!shooterSoftwareControl) {
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Raw power; the encoder still reads.
            shooterSoftwareControl = true;
        }
        shooter.setPower(shooterCommandedPower);
    }

    /*
     * Recovery overshoot (2026-11-29 TeleOp shot logs): the velocity reading lags the flywheel by
     * ~60 ms, so full power stayed on until the reading was within 60 RPM while the flywheel was
     * really ~200 RPM further on. It then overshot to 3340-3470 RPM (target ~3225) and, with no
     * braking, coasted down for 300-500 ms, so the next ball left 3-7% fast. While the flywheel is
     * clearly speeding up, the controller now acts on where the reading will be FEED_BOOST_LEAD_S
     * from now. Steady holding and the drop when a ball goes through are unchanged.
     */
    public static boolean FEED_BOOST_PREDICT = true;
    public static double FEED_BOOST_LEAD_S = 0.10; // Simulated with 30-60 ms reading lag: no undershoot, balls within ~2%.
    /** Only predict above this acceleration; one 42.9 RPM reading step over the window is below it. */
    public static double FEED_PREDICT_MIN_SLOPE_RPM_S = 1500;
    /** Slope is measured over at least this long so reading steps do not look like acceleration. */
    public static double FEED_SLOPE_WINDOW_MS = 50;
    /** Flywheel speed-up rate while feeding (RPM/s), for telemetry/logs. */
    public double shooterRpmSlope;
    private final double[] feedT = new double[16], feedRpm = new double[16];
    private int feedSamples, feedNext;

    /** Error the feeding controller acts on: the predicted error while clearly accelerating. */
    public static double feedControlError(double errorRpm, double slopeRpmS) {
        if (FEED_BOOST_PREDICT && Double.isFinite(slopeRpmS) && slopeRpmS > FEED_PREDICT_MIN_SLOPE_RPM_S) {
            return errorRpm - slopeRpmS * FEED_BOOST_LEAD_S;
        }
        return errorRpm;
    }

    /** Store one reading; returns RPM/s against the newest reading at least FEED_SLOPE_WINDOW_MS old (else 0). */
    private double recordFeedSample(double nowMs, double rpm) {
        double slope = 0;
        for (int age = 0; age < feedSamples; age++) {
            int i = ((feedNext - 1 - age) % feedT.length + feedT.length) % feedT.length;
            double dt = nowMs - feedT[i];
            if (dt >= FEED_SLOPE_WINDOW_MS) {
                slope = (rpm - feedRpm[i]) / (dt / 1000.0);
                break;
            }
        }
        feedT[feedNext] = nowMs;
        feedRpm[feedNext] = rpm;
        feedNext = (feedNext + 1) % feedT.length;
        feedSamples = Math.min(feedSamples + 1, feedT.length);
        return Double.isFinite(slope) ? slope : 0;
    }

    /** Flywheel this far ABOVE target counts as not ready for the next ball (overshoot), RPM. */
    public static double FEED_OVERSPEED_RPM = 90;

    /** The shooting feed should hold the next ball: recovering (feed boost) or overshooting. */
    public boolean feedShouldWait() {
        if (!shooterOn) return false;
        double over = shooterRpm() - (targetRpm + rpmTrim);
        return shooterFeedBoost || (Double.isFinite(over) && over > FEED_OVERSPEED_RPM);
    }

    /** Feeding power: full while boosting, else the hub PIDF law (F*target + P*error) in software. */
    public static double feedingShooterPower(double targetRpm, double errorRpm, boolean boost, double p, double f) {
        if (boost) return 1.0;
        double ticksPerRpm = SHOOTER_TICKS_PER_REV / 60.0;
        double power = (f * targetRpm * ticksPerRpm + p * errorRpm * ticksPerRpm) / HUB_PIDF_FULL_SCALE;
        return Range.clip(power, 0, 1);
    }

    /** Gate closed: hand the flywheel back to the hub velocity PIDF. */
    private void useHubShooterControl() {
        shooterFeedBoost = false;
        shooterCommandedPower = Double.NaN;
        if (shooterSoftwareControl) {
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterSoftwareControl = false;
        }
    }

    /**
     * Shooting feed: while the gate is open and the transmission pushes balls in, run it at the
     * constant TRANSMISSION_SHOOT_POWER (same direction) instead of full power, never stopping it.
     * Other powers (gate closed, backing off, outward) pass through unchanged.
     */
    public static double shootingFeedTransmission(double transmissionPower, boolean pushingThroughOpenGate) {
        return shootingFeedTransmission(transmissionPower, pushingThroughOpenGate, TRANSMISSION_SHOOT_POWER);
    }

    /** Same, with a shooting feed power chosen at run time (TeleOp V2: LB + D-pad left/right). */
    public static double shootingFeedTransmission(double transmissionPower, boolean pushingThroughOpenGate,
                                                  double shootPower) {
        if (!pushingThroughOpenGate || transmissionPower == 0) return transmissionPower;
        return Math.signum(transmissionPower) * shootPower;
    }

    /*
     * Feed waits for the flywheel (2026-11-29 TeleOp shot log + video): at a constant 0.75 feed the
     * balls went through back to back, the flywheel sat at full power the whole burst and still fell
     * to 2570-3100 RPM (target ~3225), so ball 1 flew right and the rest went 4-20% slow, fanning
     * out low and short. Now, while the flywheel is recovering (feed boost on: more than
     * FEED_BOOST_ENTER_RPM below target, until within FEED_BOOST_EXIT_RPM), the transmission holds
     * the next ball (power 0) and resumes at the shooting power once the flywheel is back. It also
     * waits while the flywheel is more than FEED_OVERSPEED_RPM above target (feedShouldWait).
     * OFF since 2026-12-02 (team request): the flywheel's inertia was raised a lot, so a ball takes far
     * less speed off it; the feed runs at a constant shooting power again. true = pause between balls.
     */
    public static boolean FEED_WAIT_FOR_FLYWHEEL = false;

    /** Shooting feed that pauses while the flywheel is not ready (flywheelRecovering = feedShouldWait()). */
    public static double shootingFeedTransmission(double transmissionPower, boolean pushingThroughOpenGate,
                                                  double shootPower, boolean flywheelRecovering) {
        if (pushingThroughOpenGate && transmissionPower != 0 && FEED_WAIT_FOR_FLYWHEEL && flywheelRecovering) {
            return 0;
        }
        return shootingFeedTransmission(transmissionPower, pushingThroughOpenGate, shootPower);
    }

    /** Record PIDF coefficients written to the hub elsewhere (V2 voltage compensation). */
    public void noteShooterPIDF(double p, double f) {
        shooterHubP = p;
        shooterHubF = f;
    }

    public void setShooterRpm(double rpm) {

        shooter.setVelocity(
                rpm * SHOOTER_TICKS_PER_REV / 60.0
        );
    }

    public double shooterRpm() {

        return shooter.getVelocity()
                * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    public boolean shooterAtSpeed() {

        return shooterOn
                && Math.abs(
                shooterRpm()
                        - (targetRpm + rpmTrim)
        ) < SHOOTER_RPM_TOLERANCE;
    }

    public boolean readyToShoot() {

        return gateCalibrated() && aimedAtTarget() && shooterAtSpeed();
    }

    public boolean gateCalibrated() {
        return gateController != null && gateController.calibrated();
    }

    public void addGateTelemetry(Telemetry telemetry) {
        telemetry.addData("Gate calibration", gateCalibrated()
                ? gateController.usingCodeDefaults ? "CODE DEFAULTS (measured)" : "SAVED for current model"
                : "REQUIRED - run Gate Calibration; no gate commands");
        if (gateController != null) {
            telemetry.addData("Gate endpoints", "OPEN=%.4f CLOSED=%.4f command=%.4f",
                    gateController.openPosition, gateController.closedPosition, gateController.command);
        }
    }

    /** Shared by calibration, TeleOp, Auto and Robot Test. Values describe commands, not shaft angle. */
    public static final class GateController {
        private final Servo servo;
        private final SharedPreferences preferences;
        public double openPosition = Double.NaN;
        public double closedPosition = Double.NaN;
        public double command = Double.NaN;
        public double markedOpen = Double.NaN;
        public double markedClosed = Double.NaN;
        public boolean usingCodeDefaults;
        private boolean armed;

        public GateController(Servo servo, SharedPreferences preferences) {
            this.servo = servo;
            this.preferences = preferences;
            openPosition = preferences.getFloat("open", Float.NaN);
            closedPosition = preferences.getFloat("closed", Float.NaN);
            if (preferences.getBoolean("disabled", false)) {
                openPosition = closedPosition = Double.NaN;
            } else if (!preferences.contains("open") && !preferences.contains("closed")) {
                openPosition = GATE_OPEN;
                closedPosition = GATE_CLOSED;
                usingCodeDefaults = true;
            }
        }

        private static boolean validPosition(double position) {
            return Double.isFinite(position) && position >= 0 && position <= 1;
        }

        private static boolean distinct(double open, double closed) {
            // Allow float persistence roundoff at the two-fine-step (0.001) boundary.
            return validPosition(open) && validPosition(closed) && Math.abs(open - closed) >= 0.000999;
        }

        public boolean calibrated() {
            return distinct(openPosition, closedPosition);
        }

        public boolean canRelease() {
            return servo instanceof PwmControl;
        }

        public void release() {
            if (canRelease()) ((PwmControl) servo).setPwmDisable();
            armed = false;
            command = Double.NaN;
        }

        /** Explicit operator action only: establish this reference with the linkage freed. */
        public void establishMidpoint() {
            markedOpen = markedClosed = Double.NaN;
            write(0.5);
        }

        public boolean jogCalibration(int direction, boolean fine) {
            if (!armed || !validPosition(command) || direction == 0) return false;
            write(Range.clip(command + Math.signum(direction) * (fine ? 0.0005 : GATE_CALIBRATION_STEP), 0, 1));
            return true;
        }

        public boolean markOpen() {
            if (!armed || !validPosition(command)) return false;
            markedOpen = command;
            return true;
        }

        public boolean markClosed() {
            if (!armed || !validPosition(command)) return false;
            markedClosed = command;
            return true;
        }

        public boolean saveMarks() {
            if (!distinct(markedOpen, markedClosed)) return false;
            boolean saved = preferences.edit().putFloat("open", (float) markedOpen)
                    .putFloat("closed", (float) markedClosed).putBoolean("disabled", false).commit();
            if (saved) {
                openPosition = markedOpen;
                closedPosition = markedClosed;
                usingCodeDefaults = false;
            }
            return saved;
        }

        public boolean forgetCalibration() {
            release();
            openPosition = closedPosition = markedOpen = markedClosed = Double.NaN;
            usingCodeDefaults = false;
            return preferences.edit().remove("open").remove("closed").putBoolean("disabled", true).commit();
        }

        public boolean commandSaved(boolean open) {
            if (!calibrated()) return false;
            write(open ? openPosition : closedPosition);
            return true;
        }

        public boolean jogWithinSaved(int direction) {
            if (!calibrated() || direction == 0) return false;
            double start = validPosition(command) ? command : closedPosition;
            write(Range.clip(start + Math.signum(direction) * GATE_JOG_STEP,
                    Math.min(openPosition, closedPosition), Math.max(openPosition, closedPosition)));
            return true;
        }

        private void write(double position) {
            if (!validPosition(position)) return;
            if (!armed || position != command) {
                servo.setPosition(position);
                if (canRelease()) ((PwmControl) servo).setPwmEnable();
            }
            command = position;
            armed = true;
        }
    }

    // =========================================
    // FEEDER
    // =========================================

    public void updateFeeder(
            boolean wantShoot,
            double intakePower
    ) {

        if (!gateCalibrated()) {
            gateOpen = feedingBall = false;
            transmission.setPower(0);
            intake.setPower(intakePower);
            return;
        }

        if (!targetVisible) {

            gateOpen = false;

        } else if (gateOpen) {

            if (feedTimer.milliseconds() > FEED_TIME_MS) {

                gateOpen = false;

                if (feedingBall) {
                    shotsFired++;
                }
            }

        } else if (wantShoot && readyToShoot()) {

            gateOpen = true;
            feedingBall = ballPresent;
            feedTimer.reset();
        }

        gateController.commandSaved(gateOpen);

        updateFeederMotors(
                gateOpen,
                wantShoot,
                intakePower
        );
    }

    // Manual TeleOp gate toggle, independent of vision.
    public void updateManualFeeder(
            boolean toggleGate,
            double intakePower
    ) {

        if (!gateCalibrated()) {
            gateOpen = false;
            transmission.setPower(0);
            intake.setPower(intakePower);
            return;
        }

        if (toggleGate) {
            gateOpen = !gateOpen;
        }

        gateController.commandSaved(gateOpen);

        updateFeederMotors(
                false,
                false,
                intakePower
        );
        // The 0.15 ball-hold intake (2026-11-25) was removed 2026-12-05 (team request): with RT/LT
        // released the intake stays off even when the ball sensor sees a ball.
    }

    private void updateFeederMotors(
            boolean feedThroughGate,
            boolean wantShoot,
            double intakePower
    ) {

        double transmissionPower;

        if (feedThroughGate) {

            transmissionPower = TRANSMISSION_FEED_POWER;

        } else if (intakePower < 0) {

            // RT intake with the gate closed: slow the transmission to half once the ball sensor
            // sees a ball (2026-11-23). With the gate open (shooting) it keeps feeding at full power.
            transmissionPower = ballPresent && !gateOpen ? -TRANSMISSION_BALL_SEEN_POWER : -TRANSMISSION_INDEX_POWER;
            transmissionPower = shootingFeedTransmission(transmissionPower, gateOpen);

        } else if (
                (intakePower > 0 || wantShoot)
                        && !ballPresent
        ) {

            transmissionPower = TRANSMISSION_INDEX_POWER;

        } else {

            transmissionPower = 0;
        }

        transmission.setPower(transmissionPower);
        intake.setPower(intakePower);
    }

    // =========================================
    // LED
    // =========================================

    public void updateLed() {

        if (led == null) return;

        // Presence of any pollen color wins, independent of the gate/shooter/tag.
        led.setPosition(ballPresent ? LED_GREEN : LED_RED);
    }

    // =========================================
    // STOP
    // =========================================

    public void stop() {

        drive(0, 0, 0);

        turret.setPower(0);
        shooter.setPower(0);

        intake.setPower(0);
        transmission.setPower(0);

        if (Limelight != null) {
            Limelight.stop();
        }
    }
}
