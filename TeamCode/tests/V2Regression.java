package org.firstinspires.ftc.teamcode.v2;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.FlowerLever;
import org.firstinspires.ftc.teamcode.Robot;

import java.lang.reflect.Proxy;
import org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoMechanisms;

import java.util.Arrays;
import java.util.Collections;

/** Hardware-free checks for the V2 aiming, targeting, shooter and sequencing logic. */
public final class V2Regression {
    static int checks;

    static void check(boolean ok, String message) {
        checks++;
        if (!ok) throw new AssertionError(message);
    }

    static void near(double actual, double expected, double tolerance, String message) {
        check(Math.abs(actual - expected) <= tolerance, message + " (expected " + expected + ", got " + actual + ")");
    }

    public static void main(String[] args) {
        // Camera-geometry tests below assume the turret axis at the chassis center; the odometry
        // tests restore the measured offset (2.70 in behind center).
        FieldAimV2.TURRET_OFFSET_FORWARD_IN = 0;
        hiveTargeting();
        fieldAim();
        quietAim();
        onePersonControls();
        flowerCommands();
        feedJamGuard();
        feedWaitTeleOps();
        distanceFilter();
        sequencer();
        voltageCompensation();
        teleOpShooterTune();
        calibrationSpeed();
        preciseSpeedReadiness();
        burstEarlyEnd();
        odometryOnlyAim();
        parkCornerRelocalize();
        carriedTurretZero();
        cameraDriftCorrection();
        System.out.println("Passed " + checks + " V2 regression checks.");
    }

    static void onePersonControls() {
        near(BioBuzzTeleOpV2.adjustedShootFeedPower(0.5, false, true), 0.55, 1e-9, "LB + D-pad right: feed speed +0.05");
        near(BioBuzzTeleOpV2.adjustedShootFeedPower(0.5, true, false), 0.45, 1e-9, "LB + D-pad left: feed speed -0.05");
        near(BioBuzzTeleOpV2.adjustedShootFeedPower(0.05, true, false), 0.05, 1e-9, "Feed speed never goes below 0.05");
        near(BioBuzzTeleOpV2.adjustedShootFeedPower(1.0, false, true), 1.0, 1e-9, "Feed speed never goes above 1.0");
        double p = 0.5; for (int i = 0; i < 3; i++) p = BioBuzzTeleOpV2.adjustedShootFeedPower(p, false, true);
        near(p, 0.65, 1e-12, "Repeated taps stay on clean 0.05 steps");
        near(Robot.shootingFeedTransmission(-1, true, 0.65), -0.65, 1e-12, "The adjusted speed drives the shooting feed");
        near(Robot.shootingFeedTransmission(-1, false, 0.65), -1, 0, "Collecting (gate closed) is not affected");
        check(!Robot.FEED_WAIT_FOR_FLYWHEEL, "The pause between balls is OFF (2026-12-02, heavier flywheel)");
        near(Robot.shootingFeedTransmission(-1, true, 0.75, true), -0.75, 1e-12, "Pause off: a recovering flywheel does not stop the feed");
        Robot.FEED_WAIT_FOR_FLYWHEEL = true; // The pause itself still works when switched back on.
        near(Robot.shootingFeedTransmission(-1, true, 0.75, true), 0, 0, "Feeding holds the next ball while the flywheel recovers");
        near(Robot.shootingFeedTransmission(-1, true, 0.75, false), -0.75, 1e-12, "...and feeds at the shooting power once it is back");
        near(Robot.shootingFeedTransmission(-1, false, 0.75, true), -1, 0, "Collecting with the gate closed never pauses");
        near(Robot.shootingFeedTransmission(0.3, false, 0.75, true), 0.3, 0, "Backing balls off is unchanged");
        Robot.FEED_WAIT_FOR_FLYWHEEL = false;
        // Turret lock (2026-12-06): touchpad toggles holding the turret at its starting position (encoder 0).
        check(BioBuzzTeleOpV2.toggledTurretLock(false, true), "Touchpad tap locks the turret");
        check(!BioBuzzTeleOpV2.toggledTurretLock(true, true), "A second tap unlocks it");
        check(BioBuzzTeleOpV2.toggledTurretLock(true, false) && !BioBuzzTeleOpV2.toggledTurretLock(false, false),
                "No tap: the lock stays as it is");
        check(BioBuzzTeleOpV2.turretCentered(false, true), "Locked: the turret is held at its starting position");
        check(BioBuzzTeleOpV2.turretCentered(true, false), "B still centers the turret while held");
        check(!BioBuzzTeleOpV2.turretCentered(false, false), "Unlocked and B released: the turret aims again");
        near(BioBuzzTeleOpV2.AIM_NUDGE_DEG, 2, 0, "Aim nudge is 2 deg per tap");
        near(BioBuzzTeleOpV2.nudgedAimTrim(0, false, true), 2, 0, "D-pad right tap nudges the aim right (clockwise)");
        near(BioBuzzTeleOpV2.nudgedAimTrim(2, false, true), 4, 0, "Taps add up and the offset is kept");
        near(BioBuzzTeleOpV2.nudgedAimTrim(4, true, false), 2, 0, "D-pad left tap nudges back left");
        near(BioBuzzTeleOpV2.nudgedAimTrim(0, true, false), -2, 0, "Left of center goes negative");
        near(BioBuzzTeleOpV2.nudgedAimTrim(3, false, false), 3, 0, "No tap: the offset stays");
        near(BioBuzzTeleOpV2.nudgedAimTrim(Double.NaN, false, true), 2, 0, "A missing offset starts from 0");
        double in = ShotSequencerV2.INWARD_TRANSMISSION, rt = -Robot.INTAKE_POWER;
        near(BioBuzzTeleOpV2.rtIntakeTransmission(in, rt, false, false), in, 0, "RT intake runs the transmission until a ball is seen");
        near(BioBuzzTeleOpV2.rtIntakeTransmission(in, rt, false, true), Math.signum(in) * 0.5, 0,
                "RT intake + ball sensor sees a ball: transmission slows to 0.5, same direction");
        near(BioBuzzTeleOpV2.rtIntakeTransmission(in, rt, true, true), in, 0, "Gate open (X shooting): keeps feeding with a ball present");
        near(BioBuzzTeleOpV2.rtIntakeTransmission(-in, Robot.INTAKE_POWER, false, true), -in, 0, "LT (outward) is unchanged");
        near(BioBuzzTeleOpV2.rtIntakeTransmission(in, 0, false, true), in, 0, "Without RT nothing changes (e.g. X feeding)");
        near(Robot.INTAKE_COLLECT_POWER, 1.0, 0, "Collecting intake power is 1.0");
        near(Robot.TRANSMISSION_COLLECT_POWER, 0.7, 0, "Collecting transmission power is 0.7");
        near(Robot.INTAKE_BALL_SEEN_POWER, 1.0, 0, "Ball-seen intake power is 1.0");
        near(BioBuzzTeleOpV2.collectPower(-1.0, 0.7, 0.4, false, rt, false, false), -0.7, 1e-12, "RT collecting: collect power, inward");
        near(BioBuzzTeleOpV2.collectPower(-1.0, 0.7, 0.4, true, rt, false, false), -0.4, 1e-12, "RT collecting + ball seen: ball-seen power");
        near(BioBuzzTeleOpV2.collectPower(Math.signum(in) * 0.5, 0.7, 0.8, true, rt, false, false), Math.signum(in) * 0.8, 1e-12,
                "Ball-seen power may be higher than collect power");
        near(BioBuzzTeleOpV2.collectPower(-1.0, 0.7, 0.4, true, rt, true, true), -1.0, 0, "X shooting keeps full intake power");
        near(BioBuzzTeleOpV2.collectPower(-1.0, 0.7, 0.4, false, rt, false, true), -1.0, 0, "Gate open keeps full power");
        near(BioBuzzTeleOpV2.collectPower(1.0, 0.7, 0.4, true, Robot.INTAKE_POWER, false, false), 1.0, 0, "LT eject stays at full power");
        near(BioBuzzTeleOpV2.collectPower(0, 0.7, 0.4, true, 0, false, false), 0, 0, "No RT with a ball seen: intake stays off");
        // Collect Power Tuner: same rule as TeleOp V2, values start from Robot.java.
        double[] code = CollectPowerTuner.codeValues();
        check(Arrays.equals(code, new double[]{1.0, 0.7, 1.0, 0.5}), "Tuner starts from Robot.java: " + Arrays.toString(code));
        near(CollectPowerTuner.adjusted(0.7, 0.05, false, true), 0.75, 1e-12, "Tuner: right tap +0.05");
        near(CollectPowerTuner.adjusted(0.7, 0.01, true, false), 0.69, 1e-12, "Tuner: left tap -0.01");
        near(CollectPowerTuner.adjusted(0.98, 0.05, false, true), 1.0, 0, "Tuner: clamped at 1.0");
        near(CollectPowerTuner.adjusted(0.02, 0.05, true, false), 0.0, 0, "Tuner: clamped at 0");
        double[] tuned = {0.6, 0.65, 0.3, 0.45};
        double[] collect = CollectPowerTuner.powers(tuned, true, false, false);
        near(collect[0], -0.6, 1e-12, "Tuner RT: intake at collect power, inward");
        near(collect[1], Math.signum(in) * 0.65, 1e-12, "Tuner RT: transmission at collect power, inward");
        double[] seen = CollectPowerTuner.powers(tuned, true, false, true);
        near(seen[0], -0.3, 1e-12, "Tuner RT + ball: intake at ball-seen power");
        near(seen[1], Math.signum(in) * 0.45, 1e-12, "Tuner RT + ball: transmission at ball-seen power");
        double[] eject = CollectPowerTuner.powers(tuned, false, true, true);
        near(eject[0], Robot.INTAKE_POWER, 0, "Tuner LT: intake ejects at full power");
        near(eject[1], -in, 0, "Tuner LT: transmission ejects at full power");
        double[] idle = CollectPowerTuner.powers(tuned, false, false, true);
        near(idle[0], 0, 0, "Tuner idle + ball: intake off (no ball hold since 2026-12-05)");
        near(idle[1], 0, 0, "Tuner idle: transmission off");
        double[] off = CollectPowerTuner.powers(tuned, false, false, false);
        near(off[0], 0, 0, "Tuner idle, no ball: intake off");
        Gamepad pad = new Gamepad();
        pad.right_stick_x = 1;
        near(BioBuzzTeleOpV2.manualTurretPower(pad), 0, 0,
                "Chassis steering must never jog the turret in one-person TeleOp");
        pad.dpad_right = true;
        near(BioBuzzTeleOpV2.manualTurretPower(pad), 0.375, 0, "Held right D-pad jogs clockwise at 0.375");
        near(BioBuzzTeleOpV2.manualTurretPower(pad), 0.375, 0, "Jog continues while held");
        pad.dpad_left = true;
        near(BioBuzzTeleOpV2.manualTurretPower(pad), 0, 0, "Opposing jog buttons cancel");
        pad.dpad_right = false;
        near(BioBuzzTeleOpV2.manualTurretPower(pad), -0.375, 0, "Held left D-pad jogs counterclockwise");
        pad.dpad_left = false;
        near(BioBuzzTeleOpV2.manualTurretPower(pad), 0, 0, "Releasing the D-pad ends manual jog");

        // Hold-to-run intake (team preference over toggles, 2026-11-13).
        pad.right_trigger = 1;
        near(BioBuzzTeleOpV2.intakePower(pad), -Robot.INTAKE_POWER, 0, "Holding RT runs the intake inward");
        pad.left_trigger = 1;
        near(BioBuzzTeleOpV2.intakePower(pad), -Robot.INTAKE_POWER, 0, "RT wins over LT");
        pad.right_trigger = 0;
        near(BioBuzzTeleOpV2.intakePower(pad), Robot.INTAKE_POWER, 0, "Holding LT runs it outward");
        pad.left_trigger = 0;
        near(BioBuzzTeleOpV2.intakePower(pad), 0, 0, "Releasing both stops the intake");

        // Gate opens only near flywheel target; closing always works.
        check(!BioBuzzTeleOpV2.gateToggleAllowed(false, false, 3215, 3215), "Gate stays shut with the shooter off");
        check(!BioBuzzTeleOpV2.gateToggleAllowed(false, true, 3215, 3100), "Gate stays shut 115 RPM below target");
        check(BioBuzzTeleOpV2.gateToggleAllowed(false, true, 3215, 3171), "Gate opens within 50 RPM of target");
        check(!BioBuzzTeleOpV2.gateToggleAllowed(false, true, Double.NaN, 3215), "No target speed: gate stays shut");
        check(BioBuzzTeleOpV2.gateToggleAllowed(true, false, 3215, 0), "An open gate can always be closed");

        // X toggles the whole shooting sequence.
        BioBuzzTeleOpV2.ShootingToggle shoot = new BioBuzzTeleOpV2.ShootingToggle();
        check(!shoot.press(true, true, 3215, 3000) && !shoot.active, "X does nothing while the flywheel is far off speed");
        check(!shoot.press(true, false, 3215, 3215) && !shoot.active, "X does nothing without gate calibration");
        check(shoot.press(true, true, 3215, 3200) && shoot.active, "X at speed starts shooting");
        near(shoot.intakePower(0), -Robot.INTAKE_POWER, 0, "Shooting runs the intake inward");
        near(shoot.intakePower(Robot.INTAKE_POWER), -Robot.INTAKE_POWER, 0, "Shooting overrides a held LT");
        check(shoot.press(false, true, 3215, 0) && !shoot.active, "Second X always stops, even with the shooter off");
        near(shoot.intakePower(0), 0, 0, "Stopped with no trigger held: intake off");
        near(shoot.intakePower(-Robot.INTAKE_POWER), -Robot.INTAKE_POWER, 0, "Stopped: a held RT runs it again");
        near(RobotV2.ledColor(true, true), Robot.LED_VIOLET, 0, "LED is purple while shooting");
        near(RobotV2.ledColor(false, true), Robot.LED_GREEN, 0, "LED is green with pollen when not shooting");
        near(RobotV2.ledColor(false, false), Robot.LED_RED, 0, "LED is red without pollen when not shooting");
    }

    static void flowerCommands() {
        double[] position = {Double.NaN};
        Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("setPosition")) { position[0] = (double) args[0]; return null; }
                    throw new AssertionError("Unexpected servo call: " + method.getName());
                });
        FlowerLever flower = new FlowerLever(servo);
        flower.setDeployed(false);
        near(position[0], 0.785, 0, "Flower OFF commands 0.785");
        flower.setDeployed(true);
        near(position[0], 0.41, 0, "Flower ON commands 0.41");
        flower.stop();
        near(position[0], 0.785, 0, "Auto cleanup retracts flower to 0.785");

        // Two ramp servos (2026-11-28): the right one turns the opposite way (1 - left).
        double[] rightPos = {Double.NaN};
        Servo rightServo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("setPosition")) { rightPos[0] = (double) args[0]; return null; }
                    throw new AssertionError("Unexpected servo call: " + method.getName());
                });
        FlowerLever pair = new FlowerLever(servo, rightServo);
        pair.setDeployed(false);
        near(position[0], 0.785, 0, "Left flower servo OFF 0.785");
        near(rightPos[0], 0.215, 1e-9, "Right flower servo OFF is mirrored (0.215)");
        pair.setDeployed(true);
        near(position[0], 0.41, 0, "Left flower servo ON 0.41");
        near(rightPos[0], 0.57, 1e-9, "Right flower servo ON stops 0.02 before the ground (0.57, not 0.59)");
        near(FlowerLever.mirrored(0.41) - FlowerLever.RIGHT_GROUND_MARGIN, 0.57, 1e-9, "Right ON = mirrored left ON - ground margin");
        pair.moveTo(FlowerLever.CENTER_POSITION);
        near(position[0] + rightPos[0], 1.0, 1e-9, "Both servos at the 0.5 center together");
        pair.moveTo(0.3);
        near(rightPos[0], 0.7, 1e-9, "Any left command is mirrored on the right (opposite direction)");
        check(pair.hasLeft() && pair.hasRight(), "Both flower servos are driven");
    }

    static void feedWaitTeleOps() {
        check(!new BioBuzzBlueTeleOpV2().feedWaitForFlywheel() && !new BioBuzzRedTeleOpV2().feedWaitForFlywheel(),
                "Normal TeleOp V2 (blue/red): no feed wait");
        check(new BioBuzzBlueTeleOpV2FeedWait().feedWaitForFlywheel() && new BioBuzzRedTeleOpV2FeedWait().feedWaitForFlywheel(),
                "TeleOp V2 Feed Wait (blue/red): transmission waits for the flywheel");
        check(new BioBuzzBlueTeleOpV2FeedWait().teleOpAlliance() == Robot.Alliance.BLUE
                && new BioBuzzRedTeleOpV2FeedWait().teleOpAlliance() == Robot.Alliance.RED, "Feed Wait TeleOps keep their alliance");
        for (Class<?> c : new Class<?>[]{BioBuzzBlueTeleOpV2FeedWait.class, BioBuzzRedTeleOpV2FeedWait.class}) {
            com.qualcomm.robotcore.eventloop.opmode.TeleOp t = c.getAnnotation(com.qualcomm.robotcore.eventloop.opmode.TeleOp.class);
            check(t != null && t.name().endsWith("TeleOp V2 Feed Wait") && t.group().equals("Competition"),
                    "Feed Wait TeleOp is listed in Competition: " + c.getSimpleName());
        }
        check(!Robot.FEED_WAIT_FOR_FLYWHEEL, "The feed wait stays off by default");
        boolean was = Robot.FEED_WAIT_FOR_FLYWHEEL;
        Robot.FEED_WAIT_FOR_FLYWHEEL = true;
        double in = ShotSequencerV2.INWARD_TRANSMISSION;
        near(Robot.shootingFeedTransmission(in, true, 0.7, true), 0, 0, "Feed wait: transmission holds while the flywheel recovers");
        near(Robot.shootingFeedTransmission(in, true, 0.7, false), Math.signum(in) * 0.7, 1e-12, "Feed wait: feeds once back at speed");
        Robot.FEED_WAIT_FOR_FLYWHEEL = was;
        near(Robot.shootingFeedTransmission(in, true, 0.7, true), Math.signum(in) * 0.7, 1e-12, "No feed wait: always feeds");
    }

    static void feedJamGuard() {
        FeedJamGuardV2 g = new FeedJamGuardV2();
        double target = 3100, in = ShotSequencerV2.INWARD_TRANSMISSION, out = -Math.signum(in) * FeedJamGuardV2.BACKOFF_POWER;
        g.update(0, true, true, 2650, target); // A normal ball dip (~15%).
        check(!g.jammed && g.transmission(in * 0.7, 0) == in * 0.7 && g.intake(-1) == -1, "Normal ball dip: feeding continues");
        g.update(20, true, true, 2100, target); // Below 70%: wedged ball (2026-12-05 logs).
        check(g.jammed && g.jams == 1, "Flywheel below 70% of target while feeding = jam");
        near(g.intake(-1), 0, 0, "Jam: intake stops");
        near(g.transmission(in * 0.7, 20), out, 1e-12, "Jam: transmission backs off outward");
        g.update(120, true, false, 3000, target);
        check(g.jammed, "The back-off always runs its full time");
        g.update(180, true, false, 2500, target);
        check(g.jammed && g.transmission(in * 0.7, 180) == 0, "After the back-off the feed holds while the flywheel recovers");
        g.update(260, true, false, 2900, target);
        check(!g.jammed && g.transmission(in * 0.7, 260) == in * 0.7, "Back above 92% of target: feeding resumes");
        g.update(300, true, false, 1000, target);
        check(!g.jammed, "Low RPM without feeding (gate opening / reversal) is not a jam");
        g.update(320, true, true, 1000, target);
        g.update(330, false, true, 1000, target);
        check(!g.jammed && g.jams == 2, "Stopping the shot clears the jam");
        FeedJamGuardV2.ENABLED = false;
        g = new FeedJamGuardV2();
        g.update(0, true, true, 100, target);
        check(!g.jammed, "Guard off: never pauses");
        FeedJamGuardV2.ENABLED = true;
    }

    // ================================================================ HIVE cell choice

    static HiveTargetV2.Tag tag(int id, double tx, double ty, double d) {
        return new HiveTargetV2.Tag(id, tx, ty, d);
    }

    static void hiveTargeting() {
        HiveTargetV2 hive = new HiveTargetV2();
        hive.update(Arrays.asList(tag(38, -2, 5, 2.0), tag(39, 0, 5, 1.9), tag(30, 9, 9, 1.0),
                tag(50, 9, 9, 1.0)), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.LOW_IDS && hive.tagsUsed == 2, "Blue 38-41 is one CELL; red/other tags ignored");
        near(hive.txDeg, -1, 1e-9, "Aim uses the mean tx of the chosen CELL only");
        check(hive.distanceTagId == 39 && hive.distanceM == 1.9, "Distance is the nearest tag of the chosen CELL");

        // Cluster-center tx from partial views (2026-11-28 log, START cluster at 1.55 m: center -4.76).
        double[][] seen = {{42, 1.35}, {43, -2.20}, {44, -7.37}, {45, -10.82}};
        int[][] subsets = {{0, 1, 2, 3}, {0, 1}, {1, 2}, {2, 3}, {0, 3}, {0, 2}, {1, 3}, {0, 1, 2}};
        for (int[] sub : subsets) {
            java.util.List<HiveTargetV2.Tag> view = new java.util.ArrayList<>();
            StringBuilder ids = new StringBuilder();
            for (int k : sub) { view.add(tag((int) seen[k][0], seen[k][1], 3, 1.55)); ids.append((int) seen[k][0]).append(' '); }
            hive.reset();
            hive.update(view, Robot.Alliance.BLUE);
            near(hive.centerTxDeg, -4.76, 0.25, "Cluster center from tags " + ids + "(mean tx " + hive.txDeg + ")");
        }
        hive.reset();
        hive.update(Arrays.asList(tag(45, -10.82, 3, 1.55)), Robot.Alliance.BLUE);
        check(Double.isNaN(hive.centerTxDeg), "One tag gives no cluster center (vision lock stays on odometry)");
        hive.reset();
        hive.update(Arrays.asList(tag(39, -2.13, 3, 1.6), tag(38, -5.64, 3, 1.6)), Robot.Alliance.BLUE);
        check(hive.centerTxDeg > -2.13 + 1, "Far cluster 38+39 (log): the center is right of both tags: " + hive.centerTxDeg);
        // AutoPath fits the same center from Robot.clusterTagIds / clusterTagTx (2026-11-29).
        double fromIds = HiveTargetV2.clusterCenterTx(new int[]{39, 38}, new double[]{-2.13, -5.64});
        near(fromIds, hive.centerTxDeg, 1e-9, "Id-based fit (AutoPath) matches the TeleOp fit for 38+39");
        near(HiveTargetV2.clusterCenterTx(new int[]{42, 45}, new double[]{1.35, -10.82}), -4.76, 0.25,
                "Id-based fit: START cluster outer pair 42+45 centers at -4.76");
        check(Double.isNaN(HiveTargetV2.clusterCenterTx(new int[]{45}, new double[]{-10.82})),
                "Id-based fit: one tag gives no center");
        check(Double.isNaN(HiveTargetV2.clusterCenterTx(new int[]{42, 42}, new double[]{1.35, 1.40})),
                "Id-based fit: the same tag twice gives no center");
        near(HiveTargetV2.clusterCenterTx(new int[]{42, 43, 38}, new double[]{1.35, -2.20, 30}),
                HiveTargetV2.clusterCenterTx(new int[]{42, 43}, new double[]{1.35, -2.20}), 1e-9,
                "Id-based fit ignores a tag from another cluster");

        hive.reset();
        hive.update(Arrays.asList(tag(38, -10, 5, 2.0), tag(43, 10, 12, 2.2)), Robot.Alliance.BLUE);
        check(hive.bothCellsVisible && hive.cell == HiveTargetV2.Cell.HIGH_IDS,
                "With both CELLS visible, the one higher in the image (larger ty) is the target");
        near(hive.txDeg, 10, 1e-9, "Both-CELL frames no longer average the two CELLS");
        near(hive.distanceM, 2.2, 1e-9, "Distance comes from the chosen CELL, not the nearer down CELL");

        hive.update(Arrays.asList(tag(38, -10, 12.5, 2.0), tag(43, 10, 12, 2.2)), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.HIGH_IDS, "Hysteresis: a 0.5 deg ty difference does not flip the CELL");
        hive.update(Arrays.asList(tag(38, -10, 14, 2.0), tag(43, 10, 12, 2.2)), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.LOW_IDS, "A clearly higher cluster takes over (HIVE tipped)");

        double sign = HiveTargetV2.UP_CELL_TY_SIGN;
        HiveTargetV2.UP_CELL_TY_SIGN = -1;
        hive.reset();
        hive.update(Arrays.asList(tag(38, -10, 5, 2.0), tag(43, 10, 12, 2.2)), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.LOW_IDS, "UP_CELL_TY_SIGN=-1 handles an upside-down camera");
        HiveTargetV2.UP_CELL_TY_SIGN = sign;

        check(HiveTargetV2.cellOf(33, Robot.Alliance.RED) == HiveTargetV2.Cell.LOW_IDS
                && HiveTargetV2.cellOf(34, Robot.Alliance.RED) == HiveTargetV2.Cell.HIGH_IDS
                && HiveTargetV2.cellOf(38, Robot.Alliance.RED) == HiveTargetV2.Cell.NONE
                && HiveTargetV2.cellOf(45, Robot.Alliance.BLUE) == HiveTargetV2.Cell.HIGH_IDS,
                "Tag clusters: RED 30-33 / 34-37, BLUE 38-41 / 42-45");
        hive.update(Collections.<HiveTargetV2.Tag>emptyList(), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.NONE && Double.isNaN(hive.txDeg), "No tags: no target");
        hive.update(Arrays.asList(tag(40, Double.NaN, 3, 2)), Robot.Alliance.BLUE);
        check(hive.cell == HiveTargetV2.Cell.NONE, "Non-finite tx is ignored");
    }

    // ================================================================ field-anchored aim

    static final double[] T = {0};

    static FieldAimV2 aim() {
        T[0] = 0;
        return new FieldAimV2(new Robot.TurretGains(), () -> T[0]);
    }

    static FieldAimV2.Inputs pose(double turret, double x, double y, double headingDeg) {
        FieldAimV2.Inputs in = new FieldAimV2.Inputs();
        in.turretDeg = turret;
        in.minDeg = Robot.TURRET_MIN_DEG;
        in.maxDeg = Robot.TURRET_MAX_DEG;
        in.poseValid = true;
        in.xIn = x;
        in.yIn = y;
        in.headingRad = Math.toRadians(headingDeg);
        in.cameraUsable = true;
        return in;
    }

    static int frame = 0;

    static FieldAimV2.Inputs withFrame(FieldAimV2.Inputs in, double error, double range, double ageMs) {
        in.observationFresh = true;
        in.errorDeg = error;
        in.rangeIn = range;
        in.frameTimestamp = ++frame;
        in.frameAgeMs = ageMs;
        return in;
    }

    static void fieldAim() {
        // A) Driving sideways keeps the turret on the remembered field target.
        FieldAimV2 a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        check(a.targetConfirmed(), "A camera frame confirms a field target");
        near(a.targetX(), 100, 1e-6, "Target placed 100 in ahead");
        near(a.targetY(), 0, 1e-6, "Target placed straight ahead");
        boolean sawFeedforward = false;
        for (int i = 1; i <= 50; i++) {
            T[0] += 10;
            double p = a.update(pose(0, 0, i, 0));
            if (i == 10) sawFeedforward = a.velocityTerm > 0 && p > 0;
        }
        near(a.goalDeg, Math.toDegrees(Math.atan2(50, 100)), 0.01,
                "After strafing 50 in left with no vision, the goal is 26.6 deg clockwise");
        check(a.state.startsWith("FIELD TRACK"), "Without fresh frames the turret tracks from odometry");
        check(sawFeedforward, "Strafing adds clockwise feedforward before any error builds");

        // B) Chassis rotation.
        a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        T[0] += 10;
        a.update(pose(0, 0, 0, 90));
        near(a.goalDeg, 90, 1e-6, "Robot turned 90 deg CCW: turret goal 90 deg clockwise");

        // C) Feedforward is no longer limited by the 0.22 tracking cap.
        a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        T[0] += 10;
        FieldAimV2.Inputs spin = pose(30, 0, 0, 30);
        spin.omegaRadS = Math.toRadians(300);
        spin.turretVelDegS = 300;
        double spinPower = a.update(spin);
        near(spinPower, new Robot.TurretGains().kV * 300 + Robot.TURRET_KS, 1e-9,
                "300 deg/s chassis spin gets kV*300 + kS feedforward");
        check(spinPower > Robot.TURRET_TRACK_MAX_POWER, "Spin feedforward exceeds the old 0.22 total cap");

        // D) Latency: the turret angle at capture time is used.
        a = aim();
        for (int i = 0; i <= 20; i++) {
            T[0] = i * 10;
            if (i < 20) a.update(pose(i, 0, 0, 0)); // turret sweeping 100 deg/s
        }
        a.update(withFrame(pose(20, 0, 0, 0), 5, 100, 100)); // captured at t=100 ms, turret 10 deg
        near(a.goalDeg, 15, 0.05, "Frame from 100 ms ago: goal = turret-at-capture (10) + error (5)");

        // E) Reachable equivalents and unwinding.
        near(FieldAimV2.nearestReachableAngle(200, 150, -250, 194), -160, 1e-9,
                "Beyond the right limit, the equivalent angle a turn away is used");
        near(FieldAimV2.nearestReachableAngle(100, -200, -250, 194), 100, 1e-9,
                "Only in-range equivalents are chosen");
        a = aim();
        a.update(withFrame(pose(250, 0, 0, 0), 0, 100, 0)); // target at turret 250
        T[0] += 10;
        a.update(pose(250, 0, 0, 30)); // robot turns 30 CCW -> wants 280 -> beyond the +270 limit
        check(a.state.equals("UNWIND LEFT") && a.returning(), "Passing the cable limit unwinds a full turn");

        // F) No odometry: camera-only, then search (as the original).
        a = aim();
        FieldAimV2.Inputs noPose = pose(0, 0, 0, 0);
        noPose.poseValid = false;
        a.update(withFrame(noPose, 4, 100, 0));
        check(a.state.equals("CAMERA ONLY"), "Without Pinpoint the camera goal is used");
        near(a.goalDeg, 4, 1e-9, "Camera-only goal = turret + error");
        T[0] += Robot.TURRET_REACQUIRE_MS + 10;
        FieldAimV2.Inputs noPose2 = pose(0, 0, 0, 0);
        noPose2.poseValid = false;
        a.update(noPose2);
        check(a.state.startsWith("SEARCH"), "Without Pinpoint and frames it searches, like the original");

        // G) Auto: pre-aim at a guess, sweep only if the guess shows nothing.
        a = aim();
        a.searchIfLost = true;
        a.setGuess(100, 0);
        a.update(pose(0, 0, 0, 0));
        check(a.state.equals("PRE-AIM GUESS") && a.targetIsGuess(), "Auto pre-aims at the guessed HIVE");
        T[0] += FieldAimV2.GUESS_SEARCH_AFTER_MS + 10;
        a.update(pose(0, 0, 0, 0));
        check(a.state.startsWith("SEARCH (guess empty)"), "An empty guess falls back to a sweep");
        T[0] += 10;
        a.update(withFrame(pose(0, 0, 0, 0), 3, 90, 0));
        check(a.targetConfirmed() && a.state.equals("TRACK"), "A sighting ends the search and confirms the target");
        a.suppressSearch = true;
        a.clearTarget();
        a.searchIfLost = true;
        T[0] += FieldAimV2.GUESS_SEARCH_AFTER_MS + 10;
        a.update(pose(0, 0, 0, 0));
        T[0] += FieldAimV2.GUESS_SEARCH_AFTER_MS + 10;
        double held = a.update(pose(0, 0, 0, 0));
        check(held == 0 && a.state.startsWith("HOLD"), "suppressSearch holds instead of sweeping (gate open)");

        // H) TeleOp before any sighting: hold the field direction.
        a = aim();
        a.update(pose(20, 0, 0, 0));
        check(a.state.equals("FIELD HOLD") && !a.targetConfirmed(), "TeleOp holds its starting field direction");
        T[0] += 10;
        a.update(pose(20, 0, 0, 30));
        near(a.goalDeg, 50, 1e-6, "Field hold counter-rotates 30 deg for a 30 deg chassis turn");

        // I) aimed() and J) trim.
        a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 1, 100, 0));
        check(a.aimed(0), "Within 3 deg of a fresh camera-confirmed goal is aimed");
        check(!a.aimed(5), "5 deg off is not aimed");
        T[0] += FieldAimV2.AIM_MAX_OBSERVATION_AGE_MS + 10;
        a.update(pose(0, 0, 0, 0));
        check(!a.aimed(1), "A camera confirmation older than 1 s is not aimed");
        a.aimTrimDeg = 2;
        a.update(pose(0, 0, 0, 0));
        near(a.goalDeg, 3, 1e-6, "Aim trim shifts the goal immediately");

        // K) Encoder outside the soft limits recovers inward.
        a = aim();
        double recover = a.update(pose(Robot.TURRET_MAX_DEG + 3, 0, 0, 0));
        check(a.state.equals("LIMIT RECOVERY LEFT") && recover < 0, "Above the right limit, drive back left");
    }

    // ================================================================ distance filter

    static void quietAim() {
        FieldAimV2 a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        double peakGoal = 0, peakPower = 0;
        for (int i = 1; i <= 80; i++) {
            T[0] += 20;
            FieldAimV2.Inputs in = withFrame(pose(0, 0, 0, 0), i % 2 == 0 ? 1.4 : -1.4, 100, 0);
            in.turretVelDegS = i % 2 == 0 ? 8 : -8; // quantized encoder rate on a still turret
            peakPower = Math.max(peakPower, Math.abs(a.update(in)));
            peakGoal = Math.max(peakGoal, Math.abs(a.goalDeg));
        }
        check(peakGoal < 0.3 && peakPower == 0,
                "Small alternating camera/encoder noise must not kick a settled turret");

        // One bad frame (e.g. half a tag cluster blinking out) is ignored.
        T[0] += 20;
        double glitch = a.update(withFrame(pose(0, 0, 0, 0), 6, 100, 0));
        check(Math.abs(a.goalDeg) < 0.3 && glitch == 0, "A single 6 deg glitch frame does not move the turret");
        for (int i = 0; i < 5; i++) {
            T[0] += 20;
            a.update(withFrame(pose(0, 0, 0, 0), 0.2, 100, 0));
        }
        check(Math.abs(a.goalDeg) < 0.3, "Normal frames after a glitch keep the goal where it was");

        // A real jump (two agreeing frames, e.g. the HIVE tipped) is taken without smoothing.
        T[0] += 20;
        a.update(withFrame(pose(0, 0, 0, 0), 12, 100, 0));
        check(Math.abs(a.goalDeg) < 0.3, "The first frame of a jump is held for confirmation");
        T[0] += 20;
        double correction = a.update(withFrame(pose(0, 0, 0, 0), 12, 100, 0));
        near(a.goalDeg, 12, 0.001, "A confirmed target change is acquired in full on the second frame");
        check(correction > 0, "A large target change still starts the turret moving");

        // Two disagreeing big frames are both glitches.
        a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        T[0] += 20;
        a.update(withFrame(pose(0, 0, 0, 0), 8, 100, 0));
        T[0] += 20;
        a.update(withFrame(pose(0, 0, 0, 0), -8, 100, 0));
        check(Math.abs(a.goalDeg) < 0.3, "Opposite big glitches on back-to-back frames are both rejected");

        // Small sustained bias must converge instead of being mistaken for noise forever.
        a = aim();
        a.update(withFrame(pose(0, 0, 0, 0), 0, 100, 0));
        for (int i = 0; i < 60; i++) {
            T[0] += 20;
            a.update(withFrame(pose(0, 0, 0, 0), 2, 100, 0));
        }
        near(a.goalDeg, 2, 0.001, "Sustained small error converges to the measured target");
        check(a.staticTerm > 0 && a.staticTerm < Robot.TURRET_KS,
                "Near-goal corrections receive a smaller friction kick");

        // Smoothing observations must not smooth away immediate odometry compensation.
        T[0] += 10;
        a.update(pose(0, 0, 0, 30));
        near(a.goalDeg, 32, 0.001, "Heading compensation remains immediate after vision smoothing");

        a = aim();
        FieldAimV2.Inputs in = pose(0, 0, 0, 0);
        in.poseValid = false;
        a.update(withFrame(in, 0, 100, 0));
        for (int i = 1; i <= 20; i++) {
            T[0] += 20;
            in = pose(0, 0, 0, 0);
            in.poseValid = false;
            near(a.update(withFrame(in, i % 2 == 0 ? 1.4 : -1.4, 100, 0)), 0, 0,
                    "Camera-only fallback also rejects small alternating frame noise");
        }
    }

    static void distanceFilter() {
        ShotDistanceFilterV2 f = new ShotDistanceFilterV2();
        f.update(0, 2.0, Double.NaN);
        f.update(10, 2.1, Double.NaN);
        double d = f.update(20, 5.0, Double.NaN);
        near(d, 2.1, 1e-9, "One bad frame cannot move the median");
        check(f.source == ShotDistanceFilterV2.Source.VISION, "Fresh frame: vision source");
        d = f.update(500, Double.NaN, Double.NaN);
        check(f.source == ShotDistanceFilterV2.Source.HELD && d == 2.1, "Short dropout holds the distance");
        d = f.update(1100, Double.NaN, 2.4);
        check(f.source == ShotDistanceFilterV2.Source.ODOMETRY && d == 2.4, "Long dropout uses odometry range");
        d = f.update(1200, Double.NaN, Double.NaN);
        check(f.source == ShotDistanceFilterV2.Source.NONE && Double.isNaN(d), "Nothing: NaN -> default RPM");
        near(Robot.rpmForDistance(Double.NaN), Robot.TELEOP_DEFAULT_RPM, 0, "NaN distance uses the default RPM");
    }

    // ================================================================ hold-to-shoot

    static void sequencer() {
        ShotSequencerV2 s = new ShotSequencerV2();
        s.update(0, true, false, false, false, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.SPINUP && !s.gateOpen && s.waitingFor.equals("flywheel speed"),
                "Hold-to-shoot waits for the flywheel with the gate closed");
        s.update(10, true, false, true, true, true, true, false, 0);
        s.update(100, true, false, true, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.SPINUP, "The flywheel must be stable for 150 ms first");
        s.update(170, true, false, true, true, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.SPINUP && s.waitingFor.equals("turret aim"), "Then it waits for aim");
        s.update(180, true, false, true, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING && s.gateOpen, "Ready: gate opens");
        check(s.transmissionPower > 0, "Gate opening starts with an outward relief pulse");
        s.update(290, true, false, true, true, true, true, false, 0);
        check(s.transmissionPower == 0, "After relief, nothing pushes into the moving gate");
        s.update(440, true, false, true, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.FEEDING && s.intakePower == ShotSequencerV2.INWARD_INTAKE
                && s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION, "Then it feeds inward");
        s.update(450, false, false, true, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.IDLE && !s.gateOpen && s.transmissionPower == 0, "Release closes the gate");

        // Adjustable reversal (2026-12-04): defaults from Robot.java, feeding waits for it to finish.
        s = new ShotSequencerV2();
        near(s.reliefMs, Robot.GATE_RELIEF_MS, 0, "Reversal time starts at Robot.GATE_RELIEF_MS");
        near(s.reliefPower, Robot.GATE_RELIEF_POWER, 0, "Reversal power starts at Robot.GATE_RELIEF_POWER");
        check(Robot.GATE_RELIEF_MS == 100 && Robot.GATE_RELIEF_POWER == 1.0, "Default reversal: 100 ms at 1.00 power (team 2026-12-04)");
        s.reliefMs = 400; s.reliefPower = 0.5;
        s.update(0, true, true, false, true, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING, "Force shot opens the gate");
        near(s.transmissionPower, -Math.signum(ShotSequencerV2.INWARD_TRANSMISSION) * 0.5, 1e-12, "Reversal at the tuned power");
        s.update(300, true, true, false, true, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING && s.transmissionPower > 0,
                "A 400 ms reversal keeps backing off past the 250 ms gate wait");
        s.update(410, true, true, false, true, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.FEEDING && s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION,
                "Feeding starts only after the reversal ends");
        s = new ShotSequencerV2();
        s.reliefMs = 350;
        s.update(0, false, false, false, false, false, true, true, -1); // X (manual gate) with intake inward
        check(s.transmissionPower > 0, "X shooting also starts with the reversal");
        s.update(300, false, false, false, false, false, true, true, -1);
        check(s.transmissionPower > 0, "...for the whole tuned time");
        s.update(360, false, false, false, false, false, true, true, -1);
        near(s.transmissionPower, ShotSequencerV2.INWARD_TRANSMISSION, 0, "...then feeds inward");
        near(s.intakePower, -1, 0, "...with the intake inward again once the reversal is over");

        // Intake waits for the reversal and the gate (2026-12-05 logs: it squeezed balls and stalled).
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, false, true, true, -1);
        near(s.intakePower, 0, 0, "X shooting: intake holds during the reversal");
        s.update(200, false, false, false, false, false, true, true, -1);
        near(s.intakePower, 0, 0, "X shooting: intake holds until the gate is open (250 ms)");
        s.update(260, false, false, false, false, false, true, true, -1);
        near(s.intakePower, -1, 0, "X shooting: intake feeds once the gate is open");
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, false, true, true, Robot.INTAKE_POWER);
        near(s.intakePower, Robot.INTAKE_POWER, 0, "Ejecting (outward) is never held");
        s = new ShotSequencerV2();
        s.update(0, true, true, false, true, false, true, false, -1);
        near(s.intakePower, 0, 0, "Hold-to-shoot: intake holds while the gate opens");
        ShotSequencerV2.HOLD_INTAKE_WHILE_GATE_OPENS = false;
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, false, true, true, -1);
        near(s.intakePower, -1, 0, "Flag off: old behaviour (intake inward during the reversal)");
        ShotSequencerV2.HOLD_INTAKE_WHILE_GATE_OPENS = true;
        near(BioBuzzTeleOpV2.adjustedReliefMs(100, false, true), 125, 0, "Gamepad 2 D-pad up: +25 ms");
        near(BioBuzzTeleOpV2.adjustedReliefMs(100, true, false), 75, 0, "Gamepad 2 D-pad down: -25 ms");
        near(BioBuzzTeleOpV2.adjustedReliefMs(10, true, false), 0, 0, "Reversal time never goes below 0");
        near(BioBuzzTeleOpV2.adjustedReliefMs(Robot.GATE_RELIEF_MAX_MS, false, true), Robot.GATE_RELIEF_MAX_MS, 0, "...or above the max");
        near(BioBuzzTeleOpV2.adjustedReliefPower(0.30, false, true), 0.35, 1e-12, "Gamepad 2 D-pad right: +0.05 power");
        near(BioBuzzTeleOpV2.adjustedReliefPower(0.30, true, false), 0.25, 1e-12, "Gamepad 2 D-pad left: -0.05 power");
        near(BioBuzzTeleOpV2.adjustedReliefPower(0.98, false, true), 1.0, 0, "Reversal power clamps at 1.0");

        s = new ShotSequencerV2();
        s.update(0, true, true, false, true, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING, "Force shot skips aim once near speed");

        s = new ShotSequencerV2();
        s.update(0, true, false, true, true, true, false, true, -1);
        check(!s.gateOpen && s.transmissionPower == 0 && s.intakePower == -1, "No gate calibration: no gate, no transmission");

        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, false, true, false, -1);
        check(s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION, "Manual intake stacks balls against the closed gate");
        s.update(10, false, false, false, false, false, true, true, -1);
        check(s.gateOpen && s.transmissionPower > 0, "Manual gate open gets the relief pulse too");
        s.update(150, false, false, false, false, false, true, true, -1);
        check(s.transmissionPower == 0, "Manual feed waits for the gate to finish moving");
        s.update(300, false, false, false, false, false, true, true, -1);
        check(s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION, "Then driver 1 feeds as before");
    }

    // ================================================================ shooter F

    static void voltageCompensation() {
        near(RobotV2.compensatedF(Robot.SHOOTER_F_REFERENCE_VOLTS), Robot.SHOOTER_F, 1e-9, "Reference voltage keeps F");
        near(RobotV2.compensatedF(11.5), Robot.SHOOTER_F * Robot.SHOOTER_F_REFERENCE_VOLTS / 11.5, 1e-9,
                "A sagging battery raises F proportionally");
        near(RobotV2.compensatedF(5), Robot.SHOOTER_F * Robot.SHOOTER_F_REFERENCE_VOLTS / 9.0, 1e-9, "Clamped at 9 V");
        near(RobotV2.compensatedF(Double.NaN), Robot.SHOOTER_F, 0, "Missing voltage must not send NaN to the hub");
    }

    // ================================================================ early burst end

    static void teleOpShooterTune() {
        double[] applied = new double[4];
        double[] measuredRpm = {3200};
        double[] commandedVelocity = {0};
        RobotV2 v2 = new RobotV2();
        v2.robot.shooter = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getVelocity")) return measuredRpm[0] * Robot.SHOOTER_TICKS_PER_REV / 60;
                    if (method.getName().equals("setVelocity")) { commandedVelocity[0] = (double) args[0]; return null; }
                    if (!method.getName().equals("setVelocityPIDFCoefficients")) {
                        throw new AssertionError("Unexpected shooter call: " + method.getName());
                    }
                    for (int i = 0; i < 4; i++) applied[i] = (double) args[i];
                    return null;
                });
        v2.setShooterTune(BioBuzzTeleOpV2.SHOOTER_P, BioBuzzTeleOpV2.SHOOTER_REFERENCE_F);
        near(applied[0], Robot.V2_TELEOP_SHOOTER_P, 0, "V2 TeleOp installs its P immediately");
        near(applied[1], 0, 0, "V2 TeleOp keeps I at zero");
        near(applied[2], 0, 0, "V2 TeleOp keeps D at zero");
        near(applied[3], Robot.V2_TELEOP_SHOOTER_F, 0, "Before a voltage reading the measured reference F is applied");
        v2.batteryVolts = 12.0;
        v2.setShooterTune(BioBuzzTeleOpV2.SHOOTER_P, BioBuzzTeleOpV2.SHOOTER_REFERENCE_F);
        near(applied[3], Robot.V2_TELEOP_SHOOTER_F * 13.3 / 12, 1e-9, "Measured TeleOp F is normalized to 13.3 V");
        near(v2.robot.shooterHubF, applied[3], 1e-9, "The feeding hold uses the same voltage-compensated F as the hub");
        near(v2.robot.shooterHubP, Robot.V2_TELEOP_SHOOTER_P, 0, "...and the same P");
        near(Robot.SHOOTER_P, 320, 0, "AutoPath shooter P (team-tuned 2026-12-03 for the heavier flywheel)");
        near(Robot.SHOOTER_F, 11.9598, 0, "AutoPath shooter F (team-tuned 2026-12-03 for the heavier flywheel)");
        v2.robot.shooterOn = true;
        v2.robot.targetRpm = 3200;
        v2.robot.rpmTrim = 0;
        measuredRpm[0] = 3230;
        check(v2.atSpeed(), "Default 50-RPM window remains available to other V2 OpModes");
        v2.atSpeedToleranceRpm = BioBuzzTeleOpV2.SHOOTER_READY_TOLERANCE_RPM;
        check(!v2.atSpeed(), "TeleOp does not report a 30-RPM error as at speed");
        measuredRpm[0] = 3225;
        check(v2.atSpeed(), "Exactly +25 RPM is inside the inclusive READY window");
        measuredRpm[0] = 3175;
        check(v2.atSpeed(), "Exactly -25 RPM is inside the inclusive READY window");
        measuredRpm[0] = 3225.1;
        check(!v2.atSpeed(), "An error larger than 25 RPM is outside the window");
        // The encoder reads in 42.9 RPM steps: every table target must have a reading inside the window.
        for (double target : new double[]{3215, 3220, 3226, 3227.5, 3235}) {
            double below = Math.floor(target / Robot.SHOOTER_RPM_STEP) * Robot.SHOOTER_RPM_STEP;
            check(Math.min(target - below, below + Robot.SHOOTER_RPM_STEP - target)
                    <= BioBuzzTeleOpV2.SHOOTER_READY_TOLERANCE_RPM, "READY is reachable at " + target + " RPM");
        }
        measuredRpm[0] = 3280;
        check(!v2.robot.feedShouldWait(), "80 RPM over target still feeds");
        measuredRpm[0] = 3300;
        check(v2.robot.feedShouldWait(), "More than 90 RPM over target (recovery overshoot) holds the next ball");
        measuredRpm[0] = 3200;
        v2.robot.shooterFeedBoost = true;
        check(v2.robot.feedShouldWait(), "Recovering (feed boost) holds the next ball");
        v2.robot.shooterFeedBoost = false;
        check(!v2.robot.feedShouldWait(), "At target the feed runs");
        near(Robot.feedControlError(150, 0), 150, 0, "Steady flywheel: the controller uses the plain error");
        near(Robot.feedControlError(150, -4000), 150, 0, "Ball going through (slowing): plain error");
        near(Robot.feedControlError(150, 1000), 150, 0, "One reading step of jitter is not treated as acceleration");
        near(Robot.feedControlError(150, 3440), 150 - 3440 * Robot.FEED_BOOST_LEAD_S, 1e-9,
                "Recovering at 3440 RPM/s (logged): act on the reading FEED_BOOST_LEAD_S ahead");
        Robot.FEED_BOOST_PREDICT = false;
        near(Robot.feedControlError(150, 3440), 150, 0, "FEED_BOOST_PREDICT=false restores the plain error");
        Robot.FEED_BOOST_PREDICT = true;
        measuredRpm[0] = 3200;
        v2.robot.shooterOn = false;
        check(!v2.atSpeed(), "A disabled shooter never reports at speed");
        check(!v2.robot.feedShouldWait(), "A disabled shooter never holds the feed");
        for (double[] point : new double[][]{{1.43,3025},{1.58,3100},{1.95,3235},{1.605,3117.5}}) {
            v2.shotDistanceM = point[0];
            v2.runShooter(true, 0, Double.NaN);
            near(commandedVelocity[0], point[1] * Robot.SHOOTER_TICKS_PER_REV / 60, 1e-8,
                    "V2 sends the shared calibrated/interpolated RPM to the motor");
        }
        v2.runShooter(true, 1, Double.NaN);
        near(v2.commandedRpm(), 3118.5, 1e-8, "Fine calibration trim still adds to the new table");
        v2.shotDistanceM = 1.39;
        v2.runShooter(true, 0, 3235);
        near(v2.commandedRpm(), 3235, 0, "Calibration/burst RPM latch still overrides live distance");
    }

    static void calibrationSpeed() {
        ShooterCalibrationV2 c = new ShooterCalibrationV2();
        check(!c.enabled() && Double.isNaN(c.baseRpmOverride()), "Normal mode follows the distance table");
        c.adjust(true, false, false);
        near(c.trimRpm, 10, 0, "Normal up press adds 10 RPM");
        c.adjust(true, false, true);
        near(c.trimRpm, 11, 0, "LB+up adds 1 RPM");
        c.adjust(false, true, true);
        near(c.trimRpm, 10, 0, "LB+down subtracts 1 RPM");
        c.adjust(true, true, false);
        near(c.trimRpm, 10, 0, "Opposing trim inputs cancel");
        c.toggle(3200);
        check(c.enabled(), "Clicking the calibration toggle holds the current base RPM");
        near(c.baseRpmOverride() + c.trimRpm, 3210, 0, "Entering calibration preserves the current trim");
        c.adjust(false, true, false);
        near(c.baseRpmOverride() + c.trimRpm, 3200, 0, "Frozen base remains adjustable");
        c.adjust(true, false, true);
        c.toggle(3250);
        check(!c.enabled() && Double.isNaN(c.baseRpmOverride()), "Exiting returns to live table lookup");
        near(c.trimRpm, 1, 0, "Exiting preserves manual trim");
        c.toggle(3250);
        c.resetTrim();
        near(c.trimRpm, 0, 0, "Back clears trim");
        near(c.baseRpmOverride(), 3250, 0, "Clearing trim does not release the calibration lock");
        c.toggle(3250);
        c.toggle(Double.NaN);
        check(!c.enabled(), "Invalid table speed cannot create a calibration lock");
    }

    static void preciseSpeedReadiness() {
        ShotSequencerV2 s = new ShotSequencerV2();
        s.update(0, false, false, true, true, true, true, false, 0);
        s.update(75, false, false, true, true, true, true, false, 0);
        check(!s.speedStable, "A brief visit to the RPM band is not stable");
        s.update(150, false, false, true, true, true, true, false, 0);
        check(s.speedStable && s.ready, "150 ms continuously in band is ready when aimed");
        s.resetSpeedReadiness();
        s.update(160, false, false, true, true, true, true, false, 0);
        check(!s.speedStable, "A 1-RPM setpoint edit must requalify readiness");
        s.update(310, false, false, true, true, true, true, false, 0);
        check(s.speedStable, "The edited target gets its own stable interval");
        s.update(320, false, false, false, true, true, true, true, -1);
        check(!s.speedStable && s.gateOpen, "Leaving the band resets readiness without blocking manual X");
        s.update(580, false, false, false, true, true, true, true, -1);
        near(s.transmissionPower, ShotSequencerV2.INWARD_TRANSMISSION, 0,
                "Manual feed remains available outside the calibration band");
        s = new ShotSequencerV2();
        s.update(0, false, false, true, true, true, true, false, 0);
        s.update(500, false, false, true, true, true, true, false, 0);
        check(!s.speedStable, "A long gap between samples cannot claim continuous speed stability");
    }

    static final class FakeHardware implements BioBuzzAutoMechanisms.Hardware {
        boolean feeding, finished;
        @Override public BioBuzzAutoMechanisms.Observation observe() {
            return new BioBuzzAutoMechanisms.Observation(false, 0, 0, true);
        }
        @Override public void control(BioBuzzAutoMechanisms.Kind request) {
            feeding = request == BioBuzzAutoMechanisms.Kind.SHOOT;
        }
        @Override public boolean shootingBurstActive() { return feeding; }
        @Override public boolean burstFinishedEarly(int plannedBalls) { return finished && plannedBalls == 4; }
        @Override public void stopOutputs() { feeding = false; }
        @Override public void close() { feeding = false; }
    }

    static void burstEarlyEnd() {
        long[] now = {1_000_000_000L};
        FakeHardware hw = new FakeHardware();
        BioBuzzAutoMechanisms m = new BioBuzzAutoMechanisms(hw);
        m.setFaultTolerant(true);
        m.observe();
        Command volley = m.command(BioBuzzAutoMechanisms.Action.shootFor(4, 2.0, 6.0), () -> now[0],
                reason -> { throw new AssertionError(reason); });
        volley.start();
        m.update();
        check(!volley.done(), "Burst starts");
        now[0] += 600_000_000L;
        m.update();
        check(!volley.done(), "Without the early signal the burst keeps its full window");
        hw.finished = true;
        now[0] += 10_000_000L;
        m.update();
        volley.done();
        now[0] += 210_000_000L;
        m.update();
        check(volley.done(), "The early signal (with the planned count) ends the burst at ~0.8 s instead of 2 s");
        volley.end(EndCondition.NATURALLY);
        m.stop();

        // Default adapters never finish early: the original timing is unchanged.
        BioBuzzAutoMechanisms.Hardware plain = new BioBuzzAutoMechanisms.Hardware() {
            @Override public BioBuzzAutoMechanisms.Observation observe() { return null; }
            @Override public void control(BioBuzzAutoMechanisms.Kind request) { }
            @Override public void stopOutputs() { }
            @Override public void close() { }
        };
        check(!plain.burstFinishedEarly(4), "The original adapter keeps the full timed burst");
    }

    /** TeleOp 2026-11-14: the turret aims only from odometry at a fixed CELL position. */
    static void odometryOnlyAim() {
        FieldAimV2.TURRET_OFFSET_FORWARD_IN = org.firstinspires.ftc.teamcode.FieldGeometry.turretForwardOffsetIn();
        double hx = RobotV2.hiveXIn(), farY = RobotV2.cellYIn(true);
        near(RobotV2.fieldCenterIn(), 70.5, 1e-9, "Field center for a 141 in field");
        near(hx - RobotV2.fieldCenterIn(), -12.75 + org.firstinspires.ftc.teamcode.FieldGeometry.HIVE_X_MEASURED_OFFSET_IN, 1e-9,
                "Our HIVE is half of the official 25.5 in from center, on the -x side, plus the measured x correction");
        near(hx, 56.3, 0.05, "Measured 2026-11-28: our HIVE (far tags' center) at x = 56.3");
        near(farY - RobotV2.cellYIn(false), 18.84, 1e-9, "The two CELLS are the official 18.84 in apart");
        FieldAimV2 a = aim();
        a.setFieldTarget(hx, farY);
        check(a.odometryOnly && a.targetConfirmed() && !a.targetIsGuess(), "A fixed field target is set");
        double x = 59.3283, y = 124.8302; // Spot 2, facing the far wall.
        double ty = y + FieldAimV2.TURRET_OFFSET_FORWARD_IN; // Turret axis 2.70 in behind center (facing +y).
        double bearing = Math.toDegrees(Math.atan2(farY - ty, hx - x));
        double expected = 90 - bearing; // Clockwise from the robot front.
        check(Math.abs(Math.abs(expected) - 180) < 8, "From spot 2 our far CELL is almost straight behind: " + expected);
        FieldAimV2.Inputs in = pose(expected, x, y, 90);
        in.minDeg = Robot.TURRET_MIN_DEG + RobotV2.TURRET_ZERO_DIRECTION_DEG;
        in.maxDeg = Robot.TURRET_MAX_DEG + RobotV2.TURRET_ZERO_DIRECTION_DEG;
        in.cameraUsable = false;
        a.update(in);
        near(a.goalDeg, expected, 1e-6, "Goal = bearing to the fixed CELL from the odometry pose");
        check(a.state.startsWith("ODOMETRY"), "State reports odometry aiming: " + a.state);
        check(a.aimed(expected), "Aimed needs no camera confirmation in odometry-only mode");
        FieldAimV2.FIXED_AIM_TRIM_DEG = -3;
        a.update(in);
        near(a.goalDeg, expected - 3, 1e-6, "FIXED_AIM_TRIM_DEG = -3 aims 3 deg further left (counterclockwise)");
        FieldAimV2.FIXED_AIM_TRIM_DEG = 0;
        a.update(in);
        check(!a.aimed(expected + 10), "Off by 10 deg is not aimed");
        FieldAimV2.Inputs cam = withFrame(pose(expected, x, y, 90), 25, 60, 0);
        cam.minDeg = in.minDeg; cam.maxDeg = in.maxDeg;
        a.update(cam);
        near(a.targetX(), hx, 1e-9, "Camera frames never move the odometry target (x)");
        near(a.targetY(), farY, 1e-9, "Camera frames never move the odometry target (y)");
        near(a.goalDeg, expected, 1e-6, "Camera error does not change the odometry goal");
        T[0] += 20000;
        a.update(in);
        check(a.state.startsWith("ODOMETRY"), "No search without the camera: " + a.state);

        // Vision lock (2026-11-29): tags of the aimed CELL in view -> the camera centers the turret.
        a.visionLock = true;
        FieldAimV2.Inputs lk = withFrame(pose(expected, x, y, 90), 2, Double.NaN, 0);
        lk.minDeg = in.minDeg; lk.maxDeg = in.maxDeg;
        a.update(lk);
        check(a.state.startsWith("VISION LOCK") && a.visionLocked(), "Tags in view: vision lock: " + a.state);
        near(a.goalDeg, expected + 2, 1e-6, "Locked: the goal centers the tags (camera says 2 deg clockwise)");
        check(a.aimed(expected + 2), "Aimed counts while vision-locked");
        T[0] += 100;
        a.update(in);
        check(a.state.startsWith("VISION LOCK"), "A short dropout keeps the lock (held 300 ms)");
        near(a.goalDeg, expected + 2, 1e-3, "...and keeps the camera's aim point from odometry");
        T[0] += 300;
        a.update(in);
        check(a.state.equals("VISION LOCK HELD") && a.visionLocked(),
                "Tags gone but the robot has not moved: the camera aim is held (no mid-volley swing): " + a.state);
        near(a.goalDeg, expected + 2, 1e-3, "...still on the camera's aim point");
        T[0] += 5000;
        a.update(in);
        check(a.state.equals("VISION LOCK HELD"), "Held for as long as the robot stays still: " + a.state);
        FieldAimV2.Inputs nudge = pose(expected + 2, x + 0.5, y, 90.5);
        nudge.minDeg = in.minDeg; nudge.maxDeg = in.maxDeg; nudge.cameraUsable = false;
        a.update(nudge);
        check(a.visionLocked(), "Half an inch / half a degree of shuffle keeps the hold: " + a.state);
        FieldAimV2.Inputs moved = pose(expected + 2, x + 2, y, 90);
        moved.minDeg = in.minDeg; moved.maxDeg = in.maxDeg; moved.cameraUsable = false;
        a.update(moved);
        check(a.state.startsWith("ODOMETRY") && !a.visionLocked(), "Tags gone and the robot moved 2 in: back to odometry: " + a.state);
        a.update(in);
        check(a.state.startsWith("ODOMETRY"), "A dropped lock stays dropped: " + a.state);
        near(a.goalDeg, expected, 1e-6, "...aiming at the fixed CELL again");
        FieldAimV2.VISION_LOCK_HOLD_WHILE_STILL = false;
        try {
            a.update(lk);
            T[0] += 400;
            a.update(in);
            check(a.state.startsWith("ODOMETRY"), "VISION_LOCK_HOLD_WHILE_STILL=false: the old 300 ms release: " + a.state);
        } finally { FieldAimV2.VISION_LOCK_HOLD_WHILE_STILL = true; }
        near(a.targetX(), hx, 1e-9, "The fixed CELL target is restored (x)");
        FieldAimV2.Inputs j1 = withFrame(pose(expected, x, y, 90), 6, Double.NaN, 0);
        j1.minDeg = in.minDeg; j1.maxDeg = in.maxDeg;
        a.update(j1);
        near(a.goalDeg, expected, 1e-6, "A 6 deg disagreement waits for a second frame (one bad frame cannot jerk the turret)");
        T[0] += 30;
        FieldAimV2.Inputs j2 = withFrame(pose(expected, x, y, 90), 6, Double.NaN, 0);
        j2.minDeg = in.minDeg; j2.maxDeg = in.maxDeg;
        a.update(j2);
        near(a.goalDeg, expected + 6, 0.05, "...and locks on once two frames agree");
        a.setFieldTarget(hx, farY);
        a.update(in);
        check(a.state.startsWith("ODOMETRY"), "A CELL switch starts from odometry");
        a.visionLock = false;
        a.clearTarget();
        check(a.hasTarget() && a.targetX() == hx, "Re-zero keeps the fixed target");
        FieldAimV2.Inputs blind = pose(10, Double.NaN, Double.NaN, Double.NaN);
        blind.poseValid = false;
        near(a.update(blind), 0, 0, "Without odometry the turret holds still");
        check(a.state.equals("NO ODOMETRY: HOLD") && !a.aimed(10), "...and is not aimed");
        near(RobotV2.TURRET_ZERO_DIRECTION_DEG, 180, 0, "TeleOp turret zero points backward, like AutoPath");

        // The CELL on the robot's half: START half -> near CELL, far half -> far CELL, with hysteresis.
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            RobotV2 v2 = new RobotV2();
            v2.odometryAim = true;
            v2.setPose(54.67, 8.16, Math.toRadians(270), 0, true); // AutoPath START
            v2.setAlliance(alliance);
            v2.chooseAimCell();
            check(!v2.aimFarCell && v2.aim.targetY() == RobotV2.cellYIn(false) && v2.aim.targetX() == hx,
                    alliance + ": in the START half the turret aims at the near CELL of our HIVE");
            v2.setPose(59.3, RobotV2.fieldCenterIn() + 2, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(!v2.aimFarCell, alliance + ": just past the center line it does not flicker to the far CELL");
            v2.setPose(59.3, 124.8, Math.toRadians(90), 0, true); // Spot 2
            v2.chooseAimCell();
            check(v2.aimFarCell && v2.aim.targetY() == RobotV2.cellYIn(true) && v2.aim.targetX() == hx,
                    alliance + ": in the far half it aims at the far CELL");
            v2.setPose(59.3, RobotV2.fieldCenterIn() - 2, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(v2.aimFarCell, alliance + ": hysteresis keeps the far CELL just past center");
            v2.setPose(59.3, 30, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(!v2.aimFarCell, alliance + ": back in the START half it returns to the near CELL");
        }
    }

    /** Right stick click re-localizes at the field corner next to the parking zone. */
    static void parkCornerRelocalize() {
        double len = org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.ROBOT_LENGTH_IN;
        double wid = org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.ROBOT_WIDTH_IN;
        double f = org.firstinspires.ftc.teamcode.FieldGeometry.FIELD_SIZE_IN;
        // 2026-12-06: refusal reasons, and the second-click override when odometry has drifted far.
        check(RobotV2.relocalizeRefusal(10, 5, 0.5, false) == null, "Re-localize: facing the far wall, stopped, 10 in off -> accepted");
        check(RobotV2.relocalizeRefusal(44, 5, 0.5, false).startsWith("refused: odometry"),
                "Re-localize: odometry 44 in off (the red matches) -> first click refused");
        check(RobotV2.relocalizeRefusal(44, 5, 0.5, true) == null, "Re-localize: a second click within 2 s overrides the distance check");
        check(RobotV2.relocalizeRefusal(120, 5, 0.5, true) == null, "The override accepts any drift, however large");
        check(RobotV2.relocalizeRefusal(10, 45, 0.5, true).startsWith("refused: face the far wall"),
                "The override never skips the facing-the-far-wall check");
        check(RobotV2.relocalizeRefusal(10, 5, 8, true).startsWith("refused: moving"), "The override never skips the stopped check");
        check(RobotV2.relocalizeRefusal(Double.NaN, Double.NaN, Double.NaN, false) != null, "NaN inputs are refused");
        near(RobotV2.RELOCALIZE_MAX_ERROR_IN, 36, 0, "One click still needs odometry within 36 in (stray clicks at the FLOWER do nothing)");
        near(RobotV2.RELOCALIZE_CONFIRM_MS, 2000, 0, "Second click within 2 s");
        // A pose jump must not look like chassis motion to the turret.
        FieldAimV2 jumpAim = aim();
        jumpAim.setFieldTarget(56.3, 80);
        for (int i = 0; i < 10; i++) { T[0] += 20; jumpAim.update(pose(180, 30, 100, 90)); }
        jumpAim.poseJumped();
        T[0] += 20;
        jumpAim.update(pose(180, 8.8, 132.7, 90));
        check(jumpAim.chassisVxInS == 0 && jumpAim.chassisVyInS == 0, "After a re-localize the pose jump is not read as chassis velocity");
        T[0] += 20;
        jumpAim.update(pose(180, 8.8, 132.7, 90));
        T[0] += 80;
        jumpAim.update(pose(180, 8.8, 132.7, 90));
        near(jumpAim.chassisVxInS, 0, 1e-9, "Velocity is measured again from the new pose");
        double[] blue = RobotV2.parkCornerPose(Robot.Alliance.BLUE, Math.toRadians(93));
        near(blue[0], wid / 2, 1e-9, "Corner x: half the robot width from the x=0 wall (facing the far wall)");
        near(blue[1], f - len / 2, 1e-9, "Corner y: half the robot length from the far wall");
        near(Math.toDegrees(blue[2]), 90, 1e-9, "Re-localize always sets heading 90 (facing the far wall)");
        double[] other = RobotV2.parkCornerPose(Robot.Alliance.BLUE, Math.toRadians(-178));
        near(other[0], blue[0], 1e-9, "The corner pose no longer depends on the measured heading");
        double[] red = RobotV2.parkCornerPose(Robot.Alliance.RED, Math.toRadians(90));
        near(red[0], blue[0], 1e-9, "Red uses the same corner in its own frame (same AutoPath)");
        near(red[1], blue[1], 1e-9, "Red corner y matches blue");
        near(org.firstinspires.ftc.teamcode.FieldGeometry.headingErrorFromFarWallDeg(Math.toRadians(95)), 5, 1e-9, "Heading 95 is 5 deg off the far wall");
        near(org.firstinspires.ftc.teamcode.FieldGeometry.headingErrorFromFarWallDeg(Math.toRadians(-270)), 0, 1e-9, "Heading -270 is the same as 90");
        near(org.firstinspires.ftc.teamcode.FieldGeometry.headingErrorFromFarWallDeg(Math.toRadians(0)), 90, 1e-9, "Facing along the wall is 90 deg off");
        check(org.firstinspires.ftc.teamcode.FieldGeometry.headingErrorFromFarWallDeg(Math.toRadians(0))
                        > org.firstinspires.ftc.teamcode.FieldGeometry.RELOCALIZE_MAX_HEADING_ERROR_DEG,
                "...so a re-localize facing along the wall is refused");
        check(Math.hypot(blue[0] - 15.7092, blue[1] - 122.0158) < 20, "The corner is next to the AutoPath park point");
    }

    /** TeleOp inherits AutoPath's turret zero (pointing backward) in the same power session. */
    static void carriedTurretZero() {
        Integer saved = Robot.carriedTurretReferenceTicks;
        try {
            Robot.carriedTurretReferenceTicks = null;
            Robot fresh = new Robot();
            check(!fresh.adoptCarriedTurretReference(), "No AutoPath this session: keep the INIT position as zero");
            Robot.carriedTurretReferenceTicks = 123;
            Robot teleOp = new Robot();
            check(teleOp.adoptCarriedTurretReference() && teleOp.turretReferenceTicks() == 123,
                    "After AutoPath, TeleOp measures the turret from AutoPath's zero");
            Robot auto = new Robot();
            auto.adoptCarriedTurretReference();
            Robot.carriedTurretReferenceTicks = null;
            auto.carryTurretReference();
            check(Robot.carriedTurretReferenceTicks == 123, "AutoPath START hands its zero on");
        } finally {
            Robot.carriedTurretReferenceTicks = saved;
        }
    }

    /** Camera drift correction: bearings to a CELL pull a drifted odometry pose back to truth. */
    static void cameraDriftCorrection() {
        org.firstinspires.ftc.teamcode.CameraPoseCorrector c = new org.firstinspires.ftc.teamcode.CameraPoseCorrector();
        double cx = org.firstinspires.ftc.teamcode.FieldGeometry.hiveXIn();
        double cy = org.firstinspires.ftc.teamcode.FieldGeometry.cellYIn(true);
        double off = FieldAimV2.TURRET_OFFSET_FORWARD_IN;
        // True poses (robot facing 90) at a few far-half spots; odometry has drifted +6 in x, -4 in y.
        double[][] truth = {{59, 125}, {45, 118}, {70, 110}, {40, 128}, {62, 120}};
        double driftX = 6, driftY = -4;
        for (int pass = 0; pass < 6; pass++) {
            for (double[] t : truth) {
                double h = Math.PI / 2;
                double tx = t[0] + off * Math.cos(h), ty = t[1] + off * Math.sin(h);
                double rel = Math.atan2(cy - ty, cx - tx) - h;          // true bearing (CCW from front)
                double turret = 150;                                     // turret angle, clockwise
                double tagOffset = -Math.toDegrees(rel) - turret;        // what the camera reports (cw)
                c.predict(10, 0.5);
                c.addBearing(t[0] + driftX, t[1] + driftY, h, turret, tagOffset, off, cx, cy);
            }
        }
        near(c.x(truth[0][0] + driftX), truth[0][0], 1.0, "Camera bearings pull the drifted x back (" + c.dxIn() + ")");
        near(c.y(truth[0][1] + driftY), truth[0][1], 1.0, "...and y (" + c.dyIn() + ")");
        near(c.dHeadingDeg(), 0, 1.5, "No real heading drift: heading correction stays small");
        for (double[] t : truth) { // What matters for the turret: the aim direction from each spot.
            double h = c.heading(Math.PI / 2);
            double px = c.x(t[0] + driftX) + off * Math.cos(h), py = c.y(t[1] + driftY) + off * Math.sin(h);
            double aimed = Math.atan2(cy - py, cx - px) - h;
            double tx = t[0] + off * Math.cos(Math.PI / 2), ty = t[1] + off * Math.sin(Math.PI / 2);
            double truthAim = Math.atan2(cy - ty, cx - tx) - Math.PI / 2;
            near(Math.toDegrees(Math.atan2(Math.sin(aimed - truthAim), Math.cos(aimed - truthAim))), 0, 0.5,
                    "After correction the turret aim from (" + t[0] + ", " + t[1] + ") is within 0.5 deg");
        }
        check(c.fixes == 30 && c.rejected == 0, "All consistent frames were used");
        // A wildly wrong frame (e.g. the other CELL) is rejected.
        int before = c.fixes;
        double ty0 = 125 + off, rel0 = Math.atan2(cy - ty0, cx - 59) - Math.PI / 2;
        c.addBearing(59 + driftX, 125 + driftY, Math.PI / 2, 150, -Math.toDegrees(rel0) - 150 + 25, off, cx, cy);
        check(c.fixes == before && c.rejected == 1, "A frame 25 deg off is rejected, not blended in");
        // Gates.
        check(org.firstinspires.ftc.teamcode.CameraPoseCorrector.steadyEnough(5, 10, 10, 50), "Slow and recent: fix allowed");
        check(!org.firstinspires.ftc.teamcode.CameraPoseCorrector.steadyEnough(40, 10, 10, 50), "Driving fast: no fix");
        check(!org.firstinspires.ftc.teamcode.CameraPoseCorrector.steadyEnough(5, 10, 200, 50), "Turret slewing: no fix");
        check(!org.firstinspires.ftc.teamcode.CameraPoseCorrector.steadyEnough(5, 10, 10, 400), "Old frame: no fix");
        // CELL mapping: audience at the far wall.
        for (int id = 30; id <= 45; id++) {
            boolean far = (id >= 30 && id <= 33) || (id >= 38 && id <= 41);
            check(org.firstinspires.ftc.teamcode.CameraPoseCorrector.clusterIsFarCell(id) == far,
                    "Tag " + id + (far ? " is on the far CELL" : " is on the START-side CELL")
                            + " (low-id cluster = far for both alliances; red verified from the 2026-12-06 match logs)");
        }
        check(RobotV2.clusterTagId(HiveTargetV2.Cell.LOW_IDS, Robot.Alliance.BLUE) == 38
                && RobotV2.clusterTagId(HiveTargetV2.Cell.HIGH_IDS, Robot.Alliance.RED) == 34, "V2 cluster -> tag id mapping");
        c.reset();
        near(c.dxIn(), 0, 0, "Re-localize clears the camera correction");

        // Drift recovery (2026-12-04): odometry heading 15 deg off after a fast spin. Every frame is
        // >12 deg off, so each was rejected forever; now 15 agreeing steady frames re-centre the filter.
        org.firstinspires.ftc.teamcode.CameraPoseCorrector d = new org.firstinspires.ftc.teamcode.CameraPoseCorrector();
        double trueH = Math.PI / 2, drift = Math.toRadians(15), sx = 59, sy = 125;
        double stx = sx + off * Math.cos(trueH), sty = sy + off * Math.sin(trueH);
        double trueRel = Math.atan2(cy - sty, cx - stx) - trueH;
        double sTurret = 150, sTag = -Math.toDegrees(trueRel) - sTurret;
        int n = org.firstinspires.ftc.teamcode.CameraPoseCorrector.RECOVER_FRAMES;
        for (int i = 0; i < n - 1; i++) d.addBearing(sx, sy, trueH + drift, sTurret, sTag, off, cx, cy);
        check(d.fixes == 0 && d.rejected == n - 1 && d.recoveries == 0,
                "Fewer than " + n + " agreeing far-off frames are still rejected (" + d.rejected + ")");
        d.addBearing(sx, sy, trueH + drift, sTurret, sTag, off, cx, cy);
        check(d.recoveries == 1 && d.fixes == 1, "Frame " + n + " agrees with the rest: the filter re-centres (" + d.status + ")");
        for (int i = 0; i < 10; i++) d.addBearing(sx, sy, trueH + drift, sTurret, sTag, off, cx, cy);
        check(d.fixes == 11 && d.recoveries == 1, "After re-centring, the same frames are accepted normally");
        near(d.lastInnovationDeg, 0, 0.5, "...and agree with the corrected pose (" + d.lastInnovationDeg + " deg)");
        double ch = d.heading(trueH + drift);
        double cpx = d.x(sx) + off * Math.cos(ch), cpy = d.y(sy) + off * Math.sin(ch);
        double fixedRel = Math.atan2(cy - cpy, cx - cpx) - ch;
        near(Math.toDegrees(Math.atan2(Math.sin(fixedRel - trueRel), Math.cos(fixedRel - trueRel))), 0, 0.5,
                "The corrected odometry aims where the camera sees the CELL again");
        // Frames that are far off but disagree with each other (glitches) never re-centre.
        org.firstinspires.ftc.teamcode.CameraPoseCorrector g = new org.firstinspires.ftc.teamcode.CameraPoseCorrector();
        for (int i = 0; i < 4 * n; i++) {
            g.addBearing(sx, sy, trueH, sTurret, sTag + (i % 2 == 0 ? 20 : -20), off, cx, cy);
        }
        check(g.recoveries == 0 && g.fixes == 0, "Alternating +/-20 deg glitches never re-centre the filter");
        org.firstinspires.ftc.teamcode.CameraPoseCorrector.RECOVER_FROM_DRIFT = false;
        try {
            org.firstinspires.ftc.teamcode.CameraPoseCorrector off2 = new org.firstinspires.ftc.teamcode.CameraPoseCorrector();
            for (int i = 0; i < 3 * n; i++) off2.addBearing(sx, sy, trueH + drift, sTurret, sTag, off, cx, cy);
            check(off2.recoveries == 0 && off2.fixes == 0, "RECOVER_FROM_DRIFT=false: the old reject-forever behaviour");
        } finally { org.firstinspires.ftc.teamcode.CameraPoseCorrector.RECOVER_FROM_DRIFT = true; }

        // Measured tag layout (2026-11-28 camera log): the far tags sit in a 9 in row, so the landmark
        // is where the VISIBLE tags are, not the CELL center.
        double[] t41 = org.firstinspires.ftc.teamcode.FieldGeometry.tagLandmarkIn(new int[]{41}, true);
        near(t41[0], 51.8, 0.05, "Tag 41 alone: landmark at its own x (51.8), not the CELL center");
        near(t41[1], 85.1, 0.05, "...on the tag row at y = 85.1");
        double[] all = org.firstinspires.ftc.teamcode.FieldGeometry.tagLandmarkIn(new int[]{38, 39, 40, 41}, true);
        near(all[0], 56.3, 0.05, "All four far tags: their center x (56.3)");
        check(org.firstinspires.ftc.teamcode.FieldGeometry.tagLandmarkIn(new int[]{44, 45}, false) == null,
                "A partial view of an unmeasured cluster gives no fix (would bias up to 4.5 in)");
        double[] start = org.firstinspires.ftc.teamcode.FieldGeometry.tagLandmarkIn(new int[]{42, 43, 44, 45}, false);
        near(start[1], 70.5 - 14.6, 1e-9, "All four START-side tags: the mirrored tag row center");
        // The field case: re-localized pose is right, only tag 41 visible. The old CELL-center landmark
        // pulled the pose several inches; the measured landmark leaves it alone.
        org.firstinspires.ftc.teamcode.CameraPoseCorrector c2 = new org.firstinspires.ftc.teamcode.CameraPoseCorrector();
        for (int i = 0; i < 40; i++) {
            double h = Math.PI / 2, px = 25.8 + off * Math.cos(h), py = 128.8 + off * Math.sin(h);
            double rel = Math.atan2(t41[1] - py, t41[0] - px) - h;
            c2.addBearing(25.8, 128.8, h, 144, -Math.toDegrees(rel) - 144, off, t41[0], t41[1]);
        }
        check(Math.hypot(c2.dxIn(), c2.dyIn()) < 0.1, "One visible tag on a correct pose: no false correction ("
                + c2.dxIn() + ", " + c2.dyIn() + ")");
        check(!org.firstinspires.ftc.teamcode.CameraPoseCorrector.steadyEnough(5, 10, 85, 50),
                "Turret at 85 deg/s (a 4+ deg error with camera latency): no fix");

        // Shot distance: the RPM table uses the Limelight straight-line distance; the odometry fallback
        // converts the floor range with the tag height above the camera, learned on the field.
        org.firstinspires.ftc.teamcode.FieldGeometry.resetLearnedShotHeight();
        near(org.firstinspires.ftc.teamcode.FieldGeometry.shotHeightIn(),
                org.firstinspires.ftc.teamcode.FieldGeometry.SHOT_HEIGHT_IN, 0, "Before learning, the default height is used");
        double floor = 60, height = 45, straight = Math.hypot(floor, height) * 0.0254;
        for (int i = 0; i < 40; i++) org.firstinspires.ftc.teamcode.FieldGeometry.learnShotHeight(straight, floor);
        near(org.firstinspires.ftc.teamcode.FieldGeometry.shotHeightIn(), 45, 0.01, "The tag height above the camera is learned");
        near(org.firstinspires.ftc.teamcode.FieldGeometry.shotDistanceM(floor), straight, 1e-6,
                "The odometry fallback then matches the camera's straight-line distance");
        org.firstinspires.ftc.teamcode.FieldGeometry.learnShotHeight(0.5, 60); // camera closer than the floor range: bad
        near(org.firstinspires.ftc.teamcode.FieldGeometry.shotHeightIn(), 45, 0.01, "Impossible samples are ignored");
        org.firstinspires.ftc.teamcode.FieldGeometry.resetLearnedShotHeight();
    }
}
