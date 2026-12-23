package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Color;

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
    // SHOOTER - MEASURED DISTANCE/RPM TABLE, TUNED PIDF
    // =========================================

    // ServoCity 5000 Series
    // 28 ticks/revolution, 1:1 belt ratio

    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    // ---- Dual-motor shooter (2026-12-17) -------------------------------------------------
    /*
     * Two motors on the flywheel for torque, four 72 mm SWYFT flywheels + 72 mm Rhino wheels for
     * inertia. Both motors get ONE power from FlywheelController (software), never the hub's
     * per-motor velocity PIDF, so they cannot fight each other. "shooter" stays the primary motor
     * (its encoder is required); "shooter2" is optional: without it in the hardware config the
     * robot runs single-motor exactly as before.
     */
    public static final String SHOOTER2_NAME = "shooter2";
    /** Primary shooter direction (reversed for every OpMode on 2026-11-23). */
    public static final DcMotorSimple.Direction SHOOTER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    /**
     * CHECK WITH "Shooter Motor Check" BEFORE SHOOTING. Positive power on shooter2 alone must spin the
     * flywheel the shooting way. FORWARD assumes the second motor is mounted mirrored (facing the
     * first across the flywheel shaft). If it is wrong the motors fight: the stall guard cuts power
     * after 1.5 s and telemetry says SHOOTER2 DIRECTION.
     */
    public static final DcMotorSimple.Direction SHOOTER2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    /**
     * Average both encoders when shooter2's encoder is plugged in and agrees with the primary
     * (within SHOOTER2_AGREE_RPM): halves the 42.9 RPM reading step. A missing or disagreeing
     * encoder is ignored and the primary alone is used.
     */
    public static boolean SHOOTER2_ENCODER_AVERAGE = true;
    public static double SHOOTER2_AGREE_RPM = 150;
    /** Both encoders above this speed with opposite signs = shooter2 direction is wrong (motors fight). */
    public static double SHOOTER2_DIRECTION_CHECK_RPM = 300;
    /**
     * Static-friction power (kS) at SHOOTER_F_REFERENCE_VOLTS, added to F * target. 0 keeps the old
     * F-only feedforward; "Shooter Motor Check" fits kS and F together (copy both).
     */
    public static final double SHOOTER_KS = 0.0;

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

    // Flywheel Tuning result 2026-12-22 (HYBRID): P=180.0, reference F=13.6014 at 13.3 V.
    public static final double SHOOTER_P = 180.0;
    public static final double SHOOTER_I = 0.0;
    public static final double SHOOTER_D = 0.0;
    public static final double SHOOTER_F = 13.6014;
    /** F is expressed at this fixed reference voltage; the tuner and V2 use the same scale. */
    public static final double SHOOTER_F_REFERENCE_VOLTS = 13.3;
    /**
     * V2 TeleOp uses the same measured tune as SHOOTER_P / SHOOTER_F above.
     * F is the reference value at SHOOTER_F_REFERENCE_VOLTS, not the live voltage-compensated F.
     * Flywheel Tuning starts from this F so tuner results and V2 TeleOp use the same scale.
     */
    public static final double V2_TELEOP_SHOOTER_P = 180.0;
    public static final double V2_TELEOP_SHOOTER_F = 13.6014;

    // ---- Feeding flywheel controller (2026-11-24) -------------------------------------------
    /*
     * Top DECODE teams (RevAmped, Meta^Infinity, Golden Dragons, BAYI RONG ZHEN) recover the flywheel
     * between closely spaced balls with FULL power until it is nearly back to target, then a gentle
     * feedforward + P hold. The hub PIDF (P=180) only reaches full power ~140 RPM below target and
     * eases off from there, so the last ~140 RPM of each recovery was slow. While the gate is open
     * the shooter now runs this controller in software; with the gate closed the hub PIDF is used.
     * 2026-12-17 (dual motors): FlywheelController runs it ALL the time, gate open or closed.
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
     * Auto: every 0.5 s read the lowest battery voltage and scale the software controller's F (and kS)
     * from SHOOTER_F (given at SHOOTER_F_REFERENCE_VOLTS), as TeleOp V2 does. Nothing is written to
     * the hub: the flywheel runs on FlywheelController since the dual-motor change (2026-12-17).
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
        shooterHubF = compensatedShooterF(SHOOTER_F, lowest);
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
    public DcMotorEx intake, transmission, shooter;
    /** Second flywheel motor, or null when "shooter2" is not in the hardware config (single motor). */
    public DcMotorEx shooter2;
    /** One power for both flywheel motors (2026-12-17). */
    public final FlywheelController flywheel = new FlywheelController();
    /** Flywheel controller clock, ms (replaceable for deterministic tests). */
    public DoubleSupplier shooterClockMs = () -> System.nanoTime() / 1e6;
    /** shooter2's encoder reading, RPM (NaN without shooter2), and how shooterRpm() was formed. */
    public double shooter2EncoderRpm = Double.NaN;
    public String shooterEncoderSource = "primary";
    /** Both encoders spinning opposite ways: SHOOTER2_DIRECTION is wrong. Latched until the shooter is off. */
    public boolean shooter2DirectionFault;

    public Servo gate, led;
    public GateController gateController;

    public NormalizedColorSensor colorSensor;
    public DistanceSensor ballDistanceSensor;

    // Capital L matches your latest hardware config.
    public Limelight3A Limelight;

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
    /**
     * P and voltage-compensated F the software flywheel controller uses, in the hub's PIDF units
     * (named for the hub PIDF they replaced; nothing is written to the hub any more).
     */
    public double shooterHubP = SHOOTER_P, shooterHubF = SHOOTER_F;
    /** Flywheel controller state, for telemetry and the run log. */
    public boolean shooterFeedBoost;
    /** Always true while the shooter is on: the flywheel runs on FlywheelController, never the hub PIDF. */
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

        shooter = hw.get(DcMotorEx.class, "shooter");
        shooter2 = hw.tryGet(DcMotorEx.class, SHOOTER2_NAME); // Optional second flywheel motor.

        // Drivetrain

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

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
    public void initMechanismsOnly(HardwareMap hw, boolean resetEncoders) {
        voltageSensors = hw.voltageSensor;
        configureBulkCaching(hw);
        intake = hw.get(DcMotorEx.class, "intake");
        transmission = hw.get(DcMotorEx.class, "transmission");
        shooter = hw.get(DcMotorEx.class, "shooter");
        shooter2 = hw.tryGet(DcMotorEx.class, SHOOTER2_NAME); // Optional second flywheel motor.
        configureMechanisms(hw, resetEncoders);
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

        // =====================================
        // SHOOTER: BOTH MOTORS ON THE SOFTWARE CONTROLLER
        // =====================================

        // Raw power on both motors (the encoders still read); FlywheelController closes the loop.
        configureShooterMotor(shooter, SHOOTER_DIRECTION);
        if (shooter2 != null) configureShooterMotor(shooter2, SHOOTER2_DIRECTION);
        shooterHubP = SHOOTER_P;
        shooterHubF = SHOOTER_F;
        shooterSoftwareControl = false;
        shooterFeedBoost = false;
        shooter2DirectionFault = false;
        flywheel.reset();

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
        updateVision();
        updateBall();
        updateLed();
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
        telemetry.addData("Aim target", aimTargetLabel());
    }

    private boolean isOurHiveTag(int id) {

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
    // VISION METADATA
    // =========================================

    public String aimTargetLabel() {
        return "GROUP MEAN (" + visionUsableMatches + " tags)";
    }

    /** Raw Limelight tag list ("id tx=..; ..") for logs. */
    public String visionTagDetails() {
        return visionTagDetails;
    }

    /** Camera frame timestamp of the last tag sighting (changes once per new frame). */
    public double targetFrameTimestamp() {
        return targetFrameTimestamp;
    }

    /** Age of the current Limelight result (capture + pipeline + USB), milliseconds. */
    public double targetFrameAgeMs() {
        return targetFrameAgeMs;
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
            driveShooterToward(targetRpm + rpmTrim);
        } else {
            stopShooterMotors();
        }
    }

    /**
     * One FlywheelController step toward {@code rpm}; the same power goes to both motors. HYBRID
     * (default): full power while the flywheel is well below target (FEED_BOOST_ENTER_RPM, held until
     * within FEED_BOOST_EXIT_RPM), otherwise the F + P law the hub used to run, now in software
     * whether the gate is open or closed (the hub's per-motor PIDF cannot drive two motors as one).
     */
    private void driveShooterToward(double rpm) {
        double measured = shooterRpm();
        checkShooter2Direction(measured);
        double power = flywheel.update(shooterClockMs.getAsDouble(), rpm, measured, shooterHubP, shooterHubF,
                compensatedShooterF(SHOOTER_KS, batteryVolts));
        if (shooter2DirectionFault) power = 0;
        shooterSoftwareControl = true;
        shooterFeedBoost = flywheel.boosting && !shooter2DirectionFault;
        shooterRpmSlope = flywheel.slopeRpmS;
        shooterCommandedPower = power;
        setShooterPower(power);
    }

    /** Shooter off: both motors to zero and the controller (boost, slope history, stall guard) reset. */
    public void stopShooterMotors() {
        flywheel.reset();
        shooterFeedBoost = false;
        shooterSoftwareControl = false;
        shooterCommandedPower = 0;
        shooter2DirectionFault = false;
        setShooterPower(0);
    }

    /** Same power to both flywheel motors; tries both even if one write fails, then rethrows. */
    public void setShooterPower(double power) {
        RuntimeException first = null;
        try {
            if (shooter != null) shooter.setPower(power);
        } catch (RuntimeException e) {
            first = e;
        }
        try {
            if (shooter2 != null) shooter2.setPower(power);
        } catch (RuntimeException e) {
            if (first == null) first = e;
        }
        if (first != null) throw first;
    }

    /** Fault text for telemetry/logs, or "" when the flywheel is healthy. */
    public String shooterFault() {
        if (shooter2DirectionFault) return "SHOOTER2 DIRECTION: the motors spin opposite ways - flip Robot.SHOOTER2_DIRECTION (run Shooter Motor Check)";
        if (flywheel.stalled) return "FLYWHEEL STALLED: power cut (motors fighting? encoder unplugged? jam?) - turn the shooter off and on";
        return "";
    }

    /** "2 motors, encoders averaged" etc., for telemetry. */
    public String shooterMotorStatus() {
        if (shooter2 == null) return "1 motor (no " + SHOOTER2_NAME + " in config)";
        return "2 motors, speed from " + shooterEncoderSource;
    }

    private void configureShooterMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Both encoders turning fast in opposite directions means shooter2's direction setting is wrong. */
    private void checkShooter2Direction(double primaryRpm) {
        double second = shooter2EncoderRpm;
        if (Double.isFinite(second) && Double.isFinite(primaryRpm)
                && Math.abs(primaryRpm) > SHOOTER2_DIRECTION_CHECK_RPM
                && Math.abs(second) > SHOOTER2_DIRECTION_CHECK_RPM
                && Math.signum(primaryRpm) != Math.signum(second)) {
            shooter2DirectionFault = true;
        }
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
    /** Flywheel speed-up rate (RPM/s), for telemetry/logs. */
    public double shooterRpmSlope;

    /** Error the feeding controller acts on: the predicted error while clearly accelerating. */
    public static double feedControlError(double errorRpm, double slopeRpmS) {
        if (FEED_BOOST_PREDICT && Double.isFinite(slopeRpmS) && slopeRpmS > FEED_PREDICT_MIN_SLOPE_RPM_S) {
            return errorRpm - slopeRpmS * FEED_BOOST_LEAD_S;
        }
        return errorRpm;
    }

    /** Flywheel this far ABOVE target counts as not ready for the next ball (overshoot), RPM. */
    public static double FEED_OVERSPEED_RPM = 90;

    /** The shooting feed should hold the next ball: recovering (feed boost) or overshooting. */
    public boolean feedShouldWait() {
        if (!shooterOn) return false;
        double over = shooterRpm() - (targetRpm + rpmTrim);
        return shooterFeedBoost || (Double.isFinite(over) && over > FEED_OVERSPEED_RPM);
    }

    /** HYBRID power: full while boosting, else the hub PIDF law (F*target + P*error). */
    public static double feedingShooterPower(double targetRpm, double errorRpm, boolean boost, double p, double f) {
        if (boost) return 1.0;
        double ticksPerRpm = SHOOTER_TICKS_PER_REV / 60.0;
        double power = (f * targetRpm * ticksPerRpm + p * errorRpm * ticksPerRpm) / HUB_PIDF_FULL_SCALE;
        return Range.clip(power, 0, 1);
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

    /** Runs the flywheel toward {@code rpm} this loop (both motors). Call every loop, like updateShooter. */
    public void setShooterRpm(double rpm) {
        driveShooterToward(rpm);
    }

    /** Flywheel speed: both encoders averaged when shooter2's reads and agrees, else the primary. */
    public double shooterRpm() {
        double primary = shooter.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        if (shooter2 == null) {
            shooter2EncoderRpm = Double.NaN;
            shooterEncoderSource = "primary";
            return primary;
        }
        shooter2EncoderRpm = shooter2.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        boolean both = encodersAgree(primary, shooter2EncoderRpm);
        shooterEncoderSource = both ? "both encoders" : "primary encoder only";
        return combinedShooterRpm(primary, shooter2EncoderRpm);
    }

    /**
     * Average of the two encoder speeds when averaging is on and they agree within
     * SHOOTER2_AGREE_RPM; otherwise the primary (an unplugged encoder reads 0 and is ignored).
     */
    public static double combinedShooterRpm(double primaryRpm, double secondRpm) {
        return encodersAgree(primaryRpm, secondRpm) ? 0.5 * (primaryRpm + secondRpm) : primaryRpm;
    }

    static boolean encodersAgree(double primaryRpm, double secondRpm) {
        if (!SHOOTER2_ENCODER_AVERAGE || !Double.isFinite(secondRpm) || !Double.isFinite(primaryRpm)) return false;
        if (secondRpm == 0 && primaryRpm != 0) return false; // Encoder not plugged in.
        return Math.abs(primaryRpm - secondRpm) <= SHOOTER2_AGREE_RPM;
    }

    public boolean shooterAtSpeed() {

        return shooterOn
                && Math.abs(
                shooterRpm()
                        - (targetRpm + rpmTrim)
        ) < SHOOTER_RPM_TOLERANCE;
    }

    public boolean readyToShoot() {

        return gateCalibrated() && shooterAtSpeed();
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

        setShooterPower(0);

        intake.setPower(0);
        transmission.setPower(0);

        if (Limelight != null) {
            Limelight.stop();
        }
    }
}