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

    /** Auto's battery-scaled F (2026-12-05): same rule as TeleOp V2, written to the hub only on real changes. */
    static void shooterVoltageCompensation() {
        double[] f = {Double.NaN}; int[] writes = {0}; double[] volts = {12.0};
        DcMotorEx shooter = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, a) -> {
                    if (method.getName().equals("setVelocityPIDFCoefficients")) { f[0] = (double) a[3]; writes[0]++; return null; }
                    throw new AssertionError("Unexpected shooter call: " + method.getName());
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
        check(writes[0] == 0, "No voltage sensors: F is left alone");
        r.useVoltageSensors(java.util.Collections.singletonList(sensor));
        r.compensateShooterForVoltage(0);
        near(f[0], Robot.compensatedShooterF(Robot.SHOOTER_F, 12.0), "12 V: hub F scaled up from the 13.3 V reference");
        check(f[0] > Robot.SHOOTER_F && r.shooterHubF == f[0], "Lower battery = larger F (software hold uses it too)");
        volts[0] = 10.0;
        r.compensateShooterForVoltage(100_000_000L);
        check(writes[0] == 1, "Voltage is re-read only every 0.5 s");
        r.compensateShooterForVoltage(600_000_000L);
        near(f[0], Robot.compensatedShooterF(Robot.SHOOTER_F, 10.0), "Sag to 10 V: F follows");
        volts[0] = 10.05;
        r.compensateShooterForVoltage(1_200_000_000L);
        check(writes[0] == 2, "A tiny voltage change does not rewrite the hub F");
    }

    public static void main(String[] args) {
        shooterVoltageCompensation();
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
        Motor turret = new Motor();
        robot.gate = gate.servo;
        Settings disabled = new Settings();
        disabled.values.put("disabled", true);
        robot.gateController = new Robot.GateController(gate.servo, disabled.prefs);
        robot.transmission = transmission.servo;
        robot.intake = intake.servo;
        robot.shooter = shooter.servo;
        robot.turret = turret.servo;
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

        turret.ticks = Robot.TURRET_MAX_TICKS;
        robot.aimTurret(false, 0.3);
        near(turret.power, 0, "Positive turret soft limit remains enforced");
        robot.aimTurret(false, -0.3);
        near(turret.power, -0.3, "Inward turret movement remains available");
        turret.ticks = Robot.TURRET_MIN_TICKS;
        robot.aimTurret(false, -0.3);
        near(turret.power, 0, "Negative turret soft limit remains enforced");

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
        for (double[] point : new double[][]{{1.43, 3025}, {1.53, 3080}, {1.58, 3100}, {1.66, 3155}, {1.95, 3235},
                {1.455, 3042.5}, {1.605, 3117.5}, {1.775, 3175}, {0.5, 3025}, {3.0, 3235}}) {
            near(Robot.rpmForDistance(point[0]), point[1], "Distance calibration/interpolation/clamp");
        }
        for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY, 0, -1}) {
            near(Robot.rpmForDistance(invalid), 3215, "Invalid distance defaults to 3215");
        }
        Robot distanceRobot = new Robot();
        Motor distanceShooter = new Motor();
        distanceRobot.shooter = distanceShooter.servo;
        distanceRobot.shooterOn = true;
        distanceRobot.gateOpen = true;
        distanceRobot.ballColor = Robot.BallColor.BLUE;
        distanceRobot.targetFresh = true;
        distanceRobot.targetDistanceMeters = 1.95;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceRobot.targetRpm, 3235, "TeleOp uses distance even with an open gate and colored ball");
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
        distanceRobot.gateOpen = false; // gate closed: back to the hub velocity PIDF
        distanceShooter.velocity = 0;
        distanceRobot.updateShooter(3235);
        check(!distanceRobot.shooterSoftwareControl && !distanceRobot.shooterFeedBoost, "Gate closed returns to the hub PIDF");
        near(distanceShooter.velocity, 3235 * tps, "Gate closed: the target reaches the hub velocity command");
        check(distanceRobot.shooterAtSpeed(), "Readiness uses the same distance target as the motor");
        distanceRobot.targetFresh = false;
        distanceRobot.targetVisible = true;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceRobot.targetRpm, 3215, "Tag loss defaults immediately despite held visibility/stale distance");
        near(distanceShooter.velocity, 3215 * Robot.SHOOTER_TICKS_PER_REV / 60,
                "Fallback RPM reaches the motor");
        distanceRobot.targetFresh = true;
        distanceRobot.targetDistanceMeters = Double.NaN;
        near(distanceRobot.distanceBasedShooterRpm(), 3215, "Visible tag without a pose uses fallback");
        distanceRobot.targetDistanceMeters = 1.52;
        distanceRobot.rpmTrim = 50;
        distanceRobot.updateShooter(distanceRobot.distanceBasedShooterRpm());
        near(distanceShooter.velocity, (Robot.rpmForDistance(1.52) + 50) * Robot.SHOOTER_TICKS_PER_REV / 60,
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
        near(Robot.rpmForDistance(1.39), 3025, "Changing a test preset copy cannot corrupt the shared table");
        System.out.println("Passed " + checks + " gate/robot control regression checks.");
    }
}
