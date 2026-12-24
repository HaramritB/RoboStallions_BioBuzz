package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

/** Runs production gate/feeder/indicator methods with recording hardware and in-memory settings. */
public final class RobotControlsRegression {
    private static int checks;
    private static void check(boolean condition, String message) {
        checks++;
        if (!condition) throw new AssertionError(message);
    }
    private static void near(double actual, double expected, String message) {
        check(Math.abs(actual - expected) < 1e-6, message + ": " + actual + " != " + expected);
    }

    private static final class Settings {
        final Map<String, Object> values = new HashMap<>();
        final Map<String, Object> pending = new HashMap<>();
        boolean storageWorks = true;
        int commits;
        final SharedPreferences.Editor editor = (SharedPreferences.Editor) Proxy.newProxyInstance(
                SharedPreferences.Editor.class.getClassLoader(), new Class<?>[]{SharedPreferences.Editor.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "putFloat":
                        case "putBoolean": pending.put((String) args[0], args[1]); return proxy;
                        case "remove": pending.put((String) args[0], null); return proxy;
                        case "commit":
                            commits++;
                            if (storageWorks) {
                                for (Map.Entry<String, Object> entry : pending.entrySet()) {
                                    if (entry.getValue() == null) values.remove(entry.getKey());
                                    else values.put(entry.getKey(), entry.getValue());
                                }
                            }
                            pending.clear();
                            return storageWorks;
                        default: throw new AssertionError("Unexpected settings edit: " + method.getName());
                    }
                });
        final SharedPreferences prefs = (SharedPreferences) Proxy.newProxyInstance(
                SharedPreferences.class.getClassLoader(), new Class<?>[]{SharedPreferences.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "getFloat":
                        case "getBoolean": return values.getOrDefault((String) args[0], args[1]);
                        case "contains": return values.containsKey((String) args[0]);
                        case "edit": return editor;
                        default: throw new AssertionError("Unexpected settings read: " + method.getName());
                    }
                });
    }

    private static final class Gate {
        int writes;
        int enables;
        int disables;
        double position;
        final Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class, PwmControl.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPosition": writes++; position = (double) args[0]; return null;
                        case "setPwmEnable": enables++; return null;
                        case "setPwmDisable": disables++; return null;
                        default: throw new AssertionError("Unexpected gate call: " + method.getName());
                    }
                });
    }

    private static final class Motor {
        double power;
        double velocity;
        int ticks;
        final DcMotorEx servo = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower": power = (double) args[0]; return null;
                        case "setVelocity": velocity = (double) args[0]; return null;
                        case "setMode": return null;
                        case "getPower": return power;
                        case "getVelocity": return velocity;
                        case "getCurrentPosition": return ticks;
                        default: throw new AssertionError("Unexpected motor call: " + method.getName());
                    }
                });
    }

    /**
     * Auto's battery-scaled F (2026-12-05): same rule as TeleOp V2. Since the dual-motor change
     * (2026-12-17) it feeds the software controller; the proxy fails on ANY hub call.
     */
    static void shooterVoltageCompensation() {
        double[] volts = {12.0};
        DcMotorEx shooter = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, a) -> {
                    throw new AssertionError("Voltage compensation must not touch the motor: " + method.getName());
                });
        com.qualcomm.robotcore.hardware.VoltageSensor sensor = (com.qualcomm.robotcore.hardware.VoltageSensor)
                Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{com.qualcomm.robotcore.hardware.VoltageSensor.class}, (proxy, method, a) -> {
                    if (method.getName().equals("getVoltage")) return volts[0];
                    throw new AssertionError("Unexpected voltage sensor call: " + method.getName());
                });
        Robot r = new Robot();
        r.shooter = shooter;
        r.compensateShooterForVoltage(0);
        near(r.shooterHubF, Robot.SHOOTER_F, "No voltage sensors: F is left alone");
        r.useVoltageSensors(java.util.Collections.singletonList(sensor));
        r.compensateShooterForVoltage(0);
        near(r.shooterHubF, Robot.compensatedShooterF(Robot.SHOOTER_F, 12.0), "12 V: controller F scaled up from the 13.3 V reference");
        check(r.shooterHubF > Robot.SHOOTER_F, "Lower battery = larger F");
        near(r.batteryVolts, 12.0, "The reading is kept for kS compensation");
        volts[0] = 10.0;
        r.compensateShooterForVoltage(100_000_000L);
        near(r.shooterHubF, Robot.compensatedShooterF(Robot.SHOOTER_F, 12.0), "Voltage is re-read only every 0.5 s");
        r.compensateShooterForVoltage(600_000_000L);
        near(r.shooterHubF, Robot.compensatedShooterF(Robot.SHOOTER_F, 10.0), "Sag to 10 V: F follows");
    }

    /** Dual-motor shooter (2026-12-17): one software power for both motors, encoder averaging, faults, modes, fit. */
    static void dualMotorShooter() {
        double tps = Robot.SHOOTER_TICKS_PER_REV / 60;
        double[] clock = {0};
        Robot r = new Robot();
        Motor one = new Motor(), two = new Motor();
        r.shooter = one.servo;
        r.shooter2 = two.servo;
        r.shooterClockMs = () -> clock[0];
        r.shooterOn = true;
        check(r.shooterMotorStatus().startsWith("2 motors"), "Telemetry reports two motors");
        r.updateShooter(3200);
        near(one.power, 1.0, "Spin-up from rest: full power (HYBRID boost), gate closed or not");
        near(two.power, one.power, "shooter2 gets exactly the same power");
        check(r.shooterFeedBoost && r.shooterSoftwareControl, "Software boost is active");

        one.velocity = 3190 * tps; two.velocity = 3230 * tps;
        near(r.shooterRpm(), 3210, "Both encoders agree: averaged (halves the 42.9 RPM reading step)");
        check(r.shooterEncoderSource.equals("both encoders"), "Telemetry says both encoders are used");
        two.velocity = 0;
        near(r.shooterRpm(), 3190, "shooter2 encoder not plugged in (reads 0): primary only");
        check(r.shooterEncoderSource.equals("primary encoder only"), "...and telemetry says so");
        two.velocity = 2800 * tps;
        near(r.shooterRpm(), 3190, "Encoders that disagree by more than 150 RPM: primary only");
        Robot.SHOOTER2_ENCODER_AVERAGE = false;
        two.velocity = 3230 * tps;
        near(r.shooterRpm(), 3190, "Averaging can be switched off");
        Robot.SHOOTER2_ENCODER_AVERAGE = true;

        one.velocity = two.velocity = 3200 * tps; clock[0] += 20;
        r.updateShooter(3200);
        double ff = Robot.SHOOTER_F * 3200 * tps / 32767.0;
        check(!r.shooterFeedBoost, "At target the boost ends");
        near(one.power, ff, "At target: feedforward hold (F * target)");
        near(two.power, ff, "...on both motors");
        near(r.flywheel.targetRpm, 3200, "The controller holds the commanded target");

        // A reversed shooter2 shows up as encoders spinning opposite ways: cut both motors.
        one.velocity = 1500 * tps; two.velocity = -1500 * tps; clock[0] += 20;
        r.updateShooter(3200);
        check(r.shooter2DirectionFault && one.power == 0 && two.power == 0,
                "Encoders spinning opposite ways = SHOOTER2_DIRECTION wrong: both motors cut");
        check(r.shooterFault().startsWith("SHOOTER2 DIRECTION"), "Telemetry names the fault");
        one.velocity = two.velocity = 3000 * tps; clock[0] += 20;
        r.updateShooter(3200);
        near(one.power, 0, "The direction fault stays latched while the shooter stays on");
        r.shooterOn = false;
        r.updateShooter(3200);
        check(!r.shooter2DirectionFault && one.power == 0 && two.power == 0, "Shooter off clears the fault");

        // Motors fighting with no encoder on shooter2: the flywheel never turns -> stall guard.
        r.shooterOn = true;
        one.velocity = two.velocity = 0;
        for (int i = 0; i < 74; i++) { r.updateShooter(3200); clock[0] += 20; }
        check(!r.flywheel.stalled && one.power == 1.0, "Under 1.5 s at full power: still trying");
        for (int i = 0; i < 4; i++) { r.updateShooter(3200); clock[0] += 20; }
        check(r.flywheel.stalled && one.power == 0 && two.power == 0,
                "1.5 s of full power with the flywheel stopped: stall guard cuts both motors");
        check(r.shooterFault().startsWith("FLYWHEEL STALLED"), "Telemetry names the stall");
        r.shooterOn = false;
        r.updateShooter(3200);
        check(!r.flywheel.stalled, "Shooter off re-arms the stall guard");
        r.shooterOn = true;
        double rpm = 0;
        for (int i = 0; i < 200; i++) {
            one.velocity = two.velocity = rpm * tps;
            r.updateShooter(3200);
            rpm = Math.min(3200, rpm + 25 * one.power); // A slow, heavy flywheel: ~1.3 s from rest.
            clock[0] += 20;
        }
        check(!r.flywheel.stalled && Math.abs(rpm - 3200) < 50, "A normal (even slow) spin-up never trips the stall guard");

        one.power = two.power = 0.5;
        r.stopShooterMotors();
        check(one.power == 0 && two.power == 0, "stopShooterMotors stops both motors");
        DcMotorEx failing = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, a) -> { throw new IllegalStateException("write failed"); });
        r.shooter = failing;
        two.power = 0.5;
        boolean threw = false;
        try { r.setShooterPower(0); } catch (IllegalStateException e) { threw = true; }
        check(threw && two.power == 0, "A failed write on one motor still stops the other, then reports the failure");
        r.shooter = one.servo;

        Robot single = new Robot();
        Motor only = new Motor();
        single.shooter = only.servo;
        single.shooterClockMs = () -> clock[0];
        only.velocity = 3100 * tps;
        near(single.shooterRpm(), 3100, "No shooter2 in config: primary encoder, as before");
        check(single.shooterMotorStatus().startsWith("1 motor"), "Telemetry reports one motor");
        single.shooterOn = true;
        single.updateShooter(3100);
        near(only.power, Robot.SHOOTER_F * 3100 * tps / 32767.0, "Single-motor robots run the same controller");

        // Controller modes, directly.
        FlywheelController c = new FlywheelController();
        check(c.mode == FlywheelController.Mode.HYBRID, "Default mode is HYBRID (bang-bang recovery + FF/P hold)");
        double p = 100, f = Robot.SHOOTER_F, ff3200 = f * 3200 * tps / 32767.0;
        near(c.update(0, 3200, 3050, p, f, 0), 1.0, "HYBRID: 150 RPM low boosts at full power");
        c.reset();
        c.mode = FlywheelController.Mode.PIDF;
        near(c.update(0, 3200, 3050, p, f, 0), ff3200 + p * 150 * tps / 32767.0, "PIDF: the hub law, no boost");
        check(!c.boosting, "PIDF never boosts");
        c.mode = FlywheelController.Mode.BANG_BANG;
        near(c.update(0, 3200, 3150, p, f, 0), 1.0, "BANG_BANG: 50 RPM low = full power");
        near(c.update(0, 3200, 3250, p, f, 0), 0.0, "BANG_BANG: 50 RPM high = off");
        near(c.update(0, 3200, 3190, p, f, 0), ff3200, "BANG_BANG: inside the band = feedforward");
        check(c.mode.next() == FlywheelController.Mode.HYBRID && FlywheelController.Mode.HYBRID.next()
                == FlywheelController.Mode.PIDF, "START in the tuner cycles HYBRID -> PIDF -> BANG_BANG");
        c.mode = FlywheelController.Mode.PIDF;
        near(c.update(0, 3200, 3200, p, f, 0.05), ff3200 + 0.05, "kS adds a constant power");
        near(c.update(0, 0, 3200, p, f, 0.05), 0, "No target: no power");
        near(c.update(0, 3200, 3900, p, f, 0), 0, "Far above target the output never goes negative (no reverse braking)");

        // Feedforward fit from the Shooter Motor Check sweep.
        double[] powers = {0.35, 0.42, 0.49, 0.56, 0.63};
        double kV = 0.00017, kS = 0.04;
        double[] rpms = new double[5], volts = new double[5], sagged = new double[5];
        for (int i = 0; i < 5; i++) {
            rpms[i] = (powers[i] - kS) / kV;
            volts[i] = Robot.SHOOTER_F_REFERENCE_VOLTS;
        }
        double[] fit = FlywheelController.fitFeedforward(powers, rpms, volts);
        near(fit[0], kS, "Fit recovers kS");
        near(fit[1], kV * 32767 / tps, "Fit recovers F in hub units");
        check(fit[2] > 0.999999, "A perfect line has r2 = 1");
        for (int i = 0; i < 5; i++) { volts[i] = 12.0; sagged[i] = (powers[i] * 12.0 / 13.3 - kS) / kV; }
        fit = FlywheelController.fitFeedforward(powers, sagged, volts);
        near(fit[0], kS, "A sagging battery is normalized to 13.3 V before fitting");
        check(FlywheelController.fitFeedforward(new double[]{0.4}, new double[]{2000}, new double[]{13}) == null,
                "One point cannot be fitted");
        double fOnly = FlywheelController.fOnlyAt(kS, kV * 32767 / tps, 3200);
        near(FlywheelController.feedforward(3200, fOnly, 0), FlywheelController.feedforward(3200, kV * 32767 / tps, kS),
                "F-only equivalent matches the kS + F feedforward at 3200 RPM");
    }

    public static void main(String[] args) {
        shooterVoltageCompensation();
        dualMotorShooter();
        Gate gate = new Gate();
        Settings defaults = new Settings();
        Robot.GateController builtIn = new Robot.GateController(gate.servo, defaults.prefs);
        check(builtIn.calibrated() && builtIn.usingCodeDefaults, "Fresh installs use the measured code defaults");
        check(gate.writes == 0 && gate.enables == 0, "Loading defaults must not move the gate");
        builtIn.commandSaved(true);
        near(gate.position, 0.39, "Code default OPEN must be the measured 0.39");
        builtIn.commandSaved(false);
        near(gate.position, 0.59, "Code default CLOSED must be the measured 0.59");
        builtIn.forgetCalibration();
        check(!new Robot.GateController(gate.servo, defaults.prefs).calibrated(),
                "Explicit calibration clear must also disable code defaults after restart");
        defaults.values.remove("disabled");
        defaults.values.put("open", 0.42f);
        check(!new Robot.GateController(gate.servo, defaults.prefs).calibrated(),
                "A partial saved pair must not mix with code defaults");
        gate = new Gate();
        Settings settings = new Settings();
        settings.values.put("disabled", true);
        Robot.GateController control = new Robot.GateController(gate.servo, settings.prefs);
        check(gate.writes == 0 && gate.enables == 0, "Loading must not move or energize the gate");
        check(!control.calibrated(), "Explicit disable must block code defaults");
        check(!control.commandSaved(true) && !control.commandSaved(false), "Missing endpoints block both recalls");
        check(!control.jogCalibration(1, false), "No jog before a known reference is established");
        check(!control.jogWithinSaved(1), "Robot Test must not bypass missing calibration");
        check(!control.markOpen() && !control.markClosed(), "Unknown shaft command cannot be marked");
        check(!control.saveMarks() && settings.commits == 0, "Both marks are required before saving");
        control.release();
        check(gate.writes == 0 && gate.disables == 1, "Release disables PWM without sending a position");

        control.establishMidpoint();
        near(gate.position, 0.5, "Explicit freed-linkage reference action");
        control.jogCalibration(1, false);
        near(gate.position, 0.51, "One normal calibration press must move 0.01");
        control.jogCalibration(-1, true);
        near(gate.position, 0.5095, "One fine press must move only 0.0005");
        int writes = gate.writes;
        check(control.markOpen(), "Mark known open endpoint");
        check(gate.writes == writes, "Marking must not move the servo");
        for (int i = 0; i < 5; i++) control.jogCalibration(-1, false);
        check(control.markClosed(), "Mark known closed endpoint");
        writes = gate.writes;
        check(control.saveMarks(), "Save two distinct endpoints atomically");
        check(gate.writes == writes && settings.commits == 1, "Saving must not move the servo");
        near(control.openPosition, 0.5095, "Open may be numerically greater than closed");
        near(control.closedPosition, 0.4595, "Closed endpoint preserves measured direction");

        Robot.GateController restored = new Robot.GateController(gate.servo, settings.prefs);
        check(restored.calibrated() && gate.writes == writes, "Reload saved endpoints without a startup jump");
        restored.commandSaved(false);
        near(gate.position, 0.4595, "Recall measured closed endpoint");
        restored.commandSaved(true);
        near(gate.position, 0.5095, "Recall measured open endpoint");
        restored.jogWithinSaved(1);
        near(gate.position, 0.5095, "Robot Test jogging stays inside saved travel");
        for (int i = 0; i < 30; i++) restored.jogWithinSaved(-1);
        near(gate.position, 0.4595, "Robot Test lower bound");
        restored.release();
        writes = gate.writes;
        check(Double.isNaN(restored.command), "Releasing PWM invalidates the commanded reference");
        check(!restored.jogCalibration(1, false) && gate.writes == writes,
                "PWM release cannot be undone by a stale calibration jog");

        restored.establishMidpoint();
        restored.markOpen();
        restored.markClosed();
        check(!restored.saveMarks(), "Identical marks must not replace a valid saved calibration");
        restored.jogCalibration(1, false);
        restored.markClosed();
        settings.storageWorks = false;
        check(!restored.saveMarks(), "Storage failure must be reported");
        near(restored.openPosition, 0.5095, "Failed save must retain previous active endpoints");
        settings.storageWorks = true;

        Robot robot = new Robot();
        Motor transmission = new Motor();
        Motor intake = new Motor();
        Motor shooter = new Motor();
        robot.gate = gate.servo;
        Settings disabled = new Settings();
        disabled.values.put("disabled", true);
        robot.gateController = new Robot.GateController(gate.servo, disabled.prefs);
        robot.transmission = transmission.servo;
        robot.intake = intake.servo;
        robot.shooter = shooter.servo;
        robot.targetVisible = true;
        robot.targetTx = 0;
        robot.shooterOn = true;
        shooter.velocity = robot.targetRpm * Robot.SHOOTER_TICKS_PER_REV / 60;
        writes = gate.writes;
        robot.updateManualFeeder(true, 1);
        robot.updateFeeder(true, 0);
        check(gate.writes == writes, "TeleOp and Auto must never send old defaults while uncalibrated");
        near(transmission.power, 0, "Uncalibrated feeding must stop transmission");
        check(!robot.readyToShoot(), "Uncalibrated gate must not authorize automatic feeding");
        robot.gateController = new Robot.GateController(gate.servo, settings.prefs);
        robot.updateManualFeeder(true, 0);
        near(gate.position, 0.5095, "TeleOp toggle uses saved open");
        robot.updateManualFeeder(true, 0);
        near(gate.position, 0.4595, "TeleOp toggle uses saved closed");
        robot.ballPresent = true;
        robot.updateFeeder(true, 0);
        near(gate.position, 0.5095, "Automatic shot uses saved open");
        near(transmission.power, Robot.TRANSMISSION_FEED_POWER, "Calibrated shot feeds");
        robot.targetVisible = false;
        robot.updateFeeder(true, 0);
        near(gate.position, 0.4595, "Tag loss closes to the saved endpoint");

        // RT intake (inward = negative) with the gate closed stops the transmission once a ball is seen.
        robot.gateOpen = false;
        robot.ballPresent = false;
        robot.updateManualFeeder(false, -Robot.INTAKE_POWER);
        near(transmission.power, -Robot.TRANSMISSION_INDEX_POWER, "RT intake runs the transmission inward until a ball is seen");
        robot.ballPresent = true;
        robot.updateManualFeeder(false, -Robot.INTAKE_POWER);
        near(transmission.power, -Robot.TRANSMISSION_BALL_SEEN_POWER, "RT intake: the ball sensor sees a ball, so the transmission slows to 0.5");
        near(Robot.TRANSMISSION_BALL_SEEN_POWER, 0.5, "Ball-seen transmission power is 0.5");
        near(intake.power, -Robot.INTAKE_POWER, "...while the intake roller keeps running");
        robot.updateManualFeeder(false, Robot.INTAKE_POWER);
        near(transmission.power, 0, "LT with a ball present is unchanged (it already stopped there)");
        robot.updateManualFeeder(true, -Robot.INTAKE_POWER); // X opens the gate: shooting
        check(robot.gateOpen, "X opened the gate");
        near(transmission.power, -Robot.TRANSMISSION_SHOOT_POWER, "With the gate open, RT keeps feeding (at the shooting power) even with a ball present");
        robot.updateManualFeeder(true, 0); // close again

        // Ball hold removed (2026-12-05): RT/LT released, gate closed, ball seen -> intake OFF.
        check(!robot.gateOpen, "Gate closed for the no-ball-hold check");
        robot.ballPresent = true;
        robot.updateManualFeeder(false, 0);
        near(intake.power, 0, "Original TeleOp: idle with a ball leaves the intake off (no 0.15 hold)");
        near(transmission.power, 0, "...and the transmission stays off");
        robot.ballPresent = false;
        robot.updateManualFeeder(false, 0);
        near(intake.power, 0, "No ball: the intake stops");

        check(restored.forgetCalibration(), "Clear calibration persistently");
        check(!restored.calibrated(), "Clear disables gate control immediately");
        check(!new Robot.GateController(gate.servo, settings.prefs).calibrated(), "Clear survives restart");
        settings.values.remove("disabled");
        for (float[] endpoints : new float[][]{{Float.NaN, 0.5f}, {-0.1f, 0.2f}, {0.1f, 1.1f}, {0.2f, 0.2f}}) {
            settings.values.put("open", endpoints[0]);
            settings.values.put("closed", endpoints[1]);
            Robot.GateController invalid = new Robot.GateController(gate.servo, settings.prefs);
            writes = gate.writes;
            check(!invalid.commandSaved(true) && gate.writes == writes, "Reject invalid stored endpoints");
        }

        Robot indicatorRobot = new Robot();
        Gate indicator = new Gate();
        indicatorRobot.led = indicator.servo;
        indicatorRobot.gateOpen = true;
        indicatorRobot.targetVisible = true;
        indicatorRobot.ballColor = Robot.BallColor.YELLOW;
        indicatorRobot.updateLed();
        near(indicator.position, Robot.LED_RED,
                "No pollen stays red even with an open gate, a tag, and a stale color");
        for (Robot.BallColor color : Robot.BallColor.values()) {
            indicatorRobot.ballColor = color;
            indicatorRobot.ballPresent = true;
            indicatorRobot.gateOpen = false;
            indicatorRobot.updateLed();
            near(indicator.position, Robot.LED_GREEN,
                    "Pollen of any color (including unclassified) is green without shooter hardware");
        }
        indicatorRobot.ballPresent = false;
        indicatorRobot.updateLed();
        near(indicator.position, Robot.LED_RED, "Removing pollen immediately restores red");
        double redPulseUs = 600 + 1800 * Robot.LED_RED;
        check(redPulseUs >= 1100 && redPulseUs < 1110,
                "Red must stay above the manufacturer's OFF boundary");
        indicatorRobot.led = null;
        indicatorRobot.updateLed();
        for (double[] point : new double[][]{{1.41, 2960}, {1.45, 2970}, {1.49, 2980}, {1.55, 3000}, {1.59, 3010},
                {1.65, 3030}, {1.70, 3050}, {1.43, 2965}, {1.52, 2990}, {1.675, 3040}, {0.5, 2960}, {3.0, 3050}}) {
            near(Robot.rpmForDistance(point[0]), point[1], "Distance calibration/interpolation/clamp");
        }
        for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY, 0, -1}) {
            near(Robot.rpmForDistance(invalid), 3215, "Invalid distance defaults to 3215");
        }
        Robot distanceRobot = new Robot();
        Motor distanceShooter = new Motor();
        distanceRobot.shooter = distanceShooter.servo;
        distanceRobot.shooterClockMs = () -> 0; // Deterministic: no slope prediction from real time.
        distanceRobot.shooterOn = true;
        distanceRobot.gateOpen = true;
        distanceRobot.ballColor = Robot.BallColor.BLUE;
        distanceRobot.targetFresh = true;
        distanceRobot.targetDistanceMeters = 1.95;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceRobot.targetRpm, 3050, "TeleOp uses distance even with an open gate and colored ball");
        near(distanceShooter.power, 1.0,
                "Gate open and the flywheel far below target: the feeding controller drives full power");
        check(distanceRobot.shooterFeedBoost && distanceRobot.shooterSoftwareControl, "Feeding boost is active");

        // Feeding controller: thresholds sit above the ~43 RPM encoder step (enter 120 low, exit 60).
        double tps = Robot.SHOOTER_TICKS_PER_REV / 60;
        near(Robot.FEED_BOOST_ENTER_RPM, 120, "Boost enters 120 RPM low (more than two velocity steps)");
        near(Robot.FEED_BOOST_EXIT_RPM, 60, "Boost exits within 60 RPM");
        check(Robot.FEED_BOOST_EXIT_RPM > Robot.SHOOTER_RPM_STEP, "Exit threshold is above one velocity step");
        distanceShooter.velocity = (3235 - 80) * tps; // 80 RPM low: still boosting (exits within 60)
        distanceRobot.updateShooter(3235);
        near(distanceShooter.power, 1.0, "Boost holds until the flywheel is within FEED_BOOST_EXIT_RPM");
        distanceShooter.velocity = (3235 - 43) * tps; // one velocity step low: back to the F+P hold
        distanceRobot.updateShooter(3235);
        check(!distanceRobot.shooterFeedBoost, "Boost ends within FEED_BOOST_EXIT_RPM of target");
        double hold = (Robot.SHOOTER_F * 3235 * tps + Robot.SHOOTER_P * 43 * tps) / 32767.0;
        near(distanceShooter.power, hold, "The hold is the hub PIDF law (F*target + P*error) in software");
        check(hold > 0.6 && hold < 0.8, "Hold power is about the feedforward plus a little P");
        distanceShooter.velocity = (3235 - 86) * tps; // two velocity steps of jitter: no false boost
        distanceRobot.updateShooter(3235);
        check(!distanceRobot.shooterFeedBoost && distanceShooter.power < 1.0, "Reading jitter at target never triggers full power");
        distanceShooter.velocity = (3235 - 300) * tps; // a ball just left: 300 RPM low
        distanceRobot.updateShooter(3235);
        check(distanceRobot.shooterFeedBoost && distanceShooter.power == 1.0, "A ball's RPM dip triggers full-power recovery");
        distanceShooter.velocity = (3235 + 40) * tps; // overshoot after recovery
        distanceRobot.updateShooter(3235);
        check(!distanceRobot.shooterFeedBoost && distanceShooter.power < (Robot.SHOOTER_F * 3235 * tps) / 32767.0,
                "Above target the hold power drops below the feedforward (P term negative)");

        // Shooting feed: constant slower transmission power with the gate open, never stopped.
        near(Robot.TRANSMISSION_SHOOT_POWER, 0.70, "Shooting feed power defaults to 0.70");
        near(Robot.shootingFeedTransmission(-1, true), -Robot.TRANSMISSION_SHOOT_POWER, "Feeding through the open gate runs at the shooting power");
        near(Robot.shootingFeedTransmission(-1, false), -1, "Gate closed (collecting) keeps full power");
        near(Robot.shootingFeedTransmission(0.3, false), 0.3, "Backing balls off is unchanged");
        near(Robot.shootingFeedTransmission(0, true), 0, "A stopped transmission is not started");
        distanceRobot.gateOpen = false; // gate closed: the SAME software controller (dual motors, 2026-12-17)
        distanceShooter.velocity = (3235 - 300) * tps;
        distanceRobot.updateShooter(3235);
        check(distanceRobot.shooterSoftwareControl && distanceRobot.shooterFeedBoost && distanceShooter.power == 1.0,
                "Gate closed: the same controller recovers at full power (the hub PIDF is never used)");
        distanceShooter.velocity = 3235 * tps;
        distanceRobot.updateShooter(3235);
        near(distanceShooter.power, (Robot.SHOOTER_F * 3235 * tps) / 32767.0, "Gate closed at target: feedforward hold");
        check(distanceRobot.shooterAtSpeed(), "Readiness uses the same distance target as the motor");
        distanceRobot.targetFresh = false;
        distanceRobot.targetVisible = true;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceRobot.targetRpm, 3215, "Tag loss defaults immediately despite held visibility/stale distance");
        near(distanceRobot.flywheel.targetRpm, 3215, "Fallback RPM reaches the flywheel controller");
        distanceRobot.targetFresh = true;
        distanceRobot.targetDistanceMeters = Double.NaN;
        near(distanceRobot.distanceBasedShooterRpm(), 3215, "Visible tag without a pose uses fallback");
        distanceRobot.targetDistanceMeters = 1.52;
        distanceRobot.rpmTrim = 50;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceRobot.flywheel.targetRpm, Robot.rpmForDistance(1.52) + 50,
                "Manual trim remains an offset to distance RPM");
        distanceRobot.shooterOn = false;
        distanceShooter.power = 1;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceShooter.power, 0, "Automatic distance targets do not turn the shooter on");
        distanceRobot.updateShooter();
        near(distanceRobot.targetRpm, Robot.rpmForDistance(1.52),
                "No-argument shooting also uses the distance table rather than old color presets");
        double[] presets = Robot.shooterCalibrationRpms();
        presets[0] = 9999;
        near(Robot.rpmForDistance(1.39), 2960, "Changing a test preset copy cannot corrupt the shared table");
        System.out.println("Passed " + checks + " gate/robot control regression checks.");
    }
}
