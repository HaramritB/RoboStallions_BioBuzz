package org.firstinspires.ftc.teamcode.v2;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.FlowerLever;
import org.firstinspires.ftc.teamcode.FlywheelController;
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
        hiveTargeting();
        robotAlign();
        robotAlignSimulation();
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
        fieldGeometryAndCellChoice();
        parkCornerRelocalize();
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

    // ================================================================ whole-robot alignment (Y)

    /** One loop: pose, and a new camera frame showing the blue far cluster centered at tx (NaN: no new frame). */
    static double alignLoop(RobotAlignV2 align, RobotV2 v2, double nowMs, double xIn, double headingDeg,
                            double centerTx, double ageMs, double stick) {
        v2.setPose(xIn, 20, Math.toRadians(headingDeg), 0, true);
        v2.frameFresh = Double.isFinite(centerTx);
        v2.frameAgeMs = ageMs;
        if (v2.frameFresh) {
            v2.hive.update(Arrays.asList(tag(38, centerTx + 4, 5, 1.6), tag(39, centerTx + 0.42 * 4, 5, 1.6),
                    tag(40, centerTx - 0.42 * 4, 5, 1.6), tag(41, centerTx - 4, 5, 1.6)), Robot.Alliance.BLUE);
        }
        return align.turn(nowMs, v2, stick, 0.4);
    }

    static void robotAlign() {
        double none = Double.NaN;
        RobotV2 v2 = new RobotV2();
        RobotAlignV2 align = new RobotAlignV2();
        near(alignLoop(align, v2, 0, 50, 90, 10, 0, 0.5), 0.2, 1e-9, "Align off: the right stick turns the robot (slow mode applied)");
        near(alignLoop(align, v2, 10, 50, 90, 10, 0, 0), 0, 0, "Align off: tags never turn the robot");

        align.toggle();
        near(alignLoop(align, v2, 20, 50, 90, none, 0, 0), 0, 0, "Y with no tags seen yet: no turn");
        check(!align.centered && align.state.startsWith("NO TAGS"), "...and telemetry says why");
        check(alignLoop(align, v2, 30, 50, 90, 10, 0, 0) > 0, "Tags right of center: turn clockwise (right)");
        near(align.errorDeg, 10, 1e-6, "Error is the tag offset");
        check(alignLoop(align, v2, 40, 50, 90, -10, 0, 0) < 0, "Tags left of center: turn counterclockwise (left)");

        // Tags blink out mid-volley: the heading goal holds while the robot is on the spot.
        alignLoop(align, v2, 50, 50, 90, 10, 0, 0);
        alignLoop(align, v2, 5000, 50, 84, none, 0, 0);
        near(align.errorDeg, 4, 1e-6, "Without tags the Pinpoint heading carries the aim (6 deg turned of 10)");
        alignLoop(align, v2, 5010, 50, 80, none, 0, 0);
        check(align.centered, "Reaching the remembered heading counts as centered");
        near(alignLoop(align, v2, 5020, 54, 80, none, 0, 0), 0, 0, "Driven 4 in without tags: the old direction is dropped");
        check(!align.centered && align.state.startsWith("NO TAGS"), "...and it is not centered any more");

        // The picture is old by the time it arrives: use the heading from when it was taken.
        align.off();
        align.toggle();
        for (int i = 0; i <= 10; i++) alignLoop(align, v2, 6000 + 10 * i, 50, 90 - i, none, 0, 0); // 100 deg/s right
        alignLoop(align, v2, 6110, 50, 79, 20, 55, 0); // Taken at t=6055, heading 84.5.
        near(align.errorDeg, 20 - 5.5, 1e-6, "Turning done since the picture was taken is not repeated");
        alignLoop(align, v2, 6120, 50, 79, 3, 400, 0);
        near(align.errorDeg, 14.5, 1e-6, "A stale frame is ignored");

        // One edge tag alone is off to the side: it can start a turn but not replace a held center.
        v2.frameFresh = true;
        v2.frameAgeMs = 0;
        v2.hive.update(Arrays.asList(tag(38, 18, 5, 1.6)), Robot.Alliance.BLUE);
        align.turn(6130, v2, 0, 1);
        near(align.errorDeg, 14.5, 1e-6, "A single tag does not replace the held cluster center");
        align.off();
        align.toggle();
        align.turn(6140, v2, 0, 1);
        near(align.errorDeg, 18, 1e-6, "A single tag alone still starts the turn");

        // Nudge.
        align.off();
        align.toggle();
        alignLoop(align, v2, 7000, 50, 90, 0, 0, 0);
        check(align.centered, "On target: centered");
        align.nudge(false, true);
        check(alignLoop(align, v2, 7010, 50, 90, 0, 0, 0) > 0, "D-pad right moves the aim right at once");
        align.nudge(true, false);
        align.nudge(true, false);
        check(alignLoop(align, v2, 7020, 50, 90, 0, 0, 0) < 0, "D-pad left moves it left");
        align.clearNudge();
        near(alignLoop(align, v2, 7030, 50, 90, 0, 0, 0), 0, 0, "BACK clears the nudge");

        // The right stick always wins.
        near(alignLoop(align, v2, 7040, 50, 90, 10, 0, 1), 0.4, 1e-9, "Right stick: the driver turns the robot");
        check(!align.active, "...and that switches the alignment off");
        align.toggle();
        near(alignLoop(align, v2, 7050, 50, 90, 10, 0, 1), 0.4, 1e-9, "Stick still held when Y is pressed: driver turns");
        check(align.active, "...but the alignment stays on, waiting for the release");
        check(alignLoop(align, v2, 7060, 50, 90, 10, 0, 0) > 0, "Stick released: the alignment takes over");
        align.toggle();
        check(!align.active && alignLoop(align, v2, 7070, 50, 90, 10, 0, 0) == 0, "Second Y switches it off");

        align.toggle();
        alignLoop(align, v2, 7080, 50, 90, 10, 0, 0);
        v2.setPose(50, 20, none, 0, true);
        near(align.turn(7090, v2, 0, 1), 0, 0, "No Pinpoint: no automatic turning");
        check(!align.centered, "...and never centered");
    }

    /**
     * Chassis turn model: speed follows power with a lag, minus friction; 30 fps camera, 80 ms old frames,
     * +/-0.3 deg noise. The real robot is unknown, so weak to strong drivetrains must all settle.
     */
    static void robotAlignSimulation() {
        for (double degSPerPower : new double[]{200, 350, 500}) {
            for (double lagS : new double[]{0.08, 0.15, 0.25}) {
                for (double friction : new double[]{0.03, 0.07}) {
                    for (double start : new double[]{-24, -8, 3, 15, 24}) {
                        String name = String.format(java.util.Locale.US, "Align sim %.0f deg/s, lag %.2f s, friction %.2f, start %+.0f deg",
                                degSPerPower, lagS, friction, start);
                        double[] r = simulateAlign(degSPerPower, lagS, friction, start);
                        check(r[0] <= 1.5, name + ": settles within 1.5 s (" + r[0] + ")");
                        check(Math.abs(r[1]) <= RobotAlignV2.RESUME_DEG, name + ": ends centered (" + r[1] + " deg)");
                        check(r[2] <= 2.0, name + ": overshoot stays small (" + r[2] + " deg)");
                    }
                }
            }
        }
    }

    /** @return {time it became centered for good (s), final true error (deg), overshoot past center (deg)} */
    static double[] simulateAlign(double degSPerPower, double lagS, double friction, double startDeg) {
        java.util.Random random = new java.util.Random(1);
        RobotAlignV2 align = new RobotAlignV2();
        RobotV2 v2 = new RobotV2();
        align.toggle();
        double error = startDeg, rate = 0, centeredAt = Double.POSITIVE_INFINITY, overshoot = 0;
        java.util.ArrayDeque<Double> past = new java.util.ArrayDeque<>(); // True error, one per ms.
        for (int ms = 0; ms < 4000; ms++) {
            past.addLast(error);
            if (past.size() > 81) past.removeFirst();
            if (ms % 15 == 0) { // One TeleOp loop.
                v2.setPose(50, 20, Math.toRadians(90 + error), Math.toRadians(-rate), true); // 90 = on target.
                v2.frameFresh = ms % 30 == 0 && ms > 80 && Math.abs(past.peekFirst()) < 27;
                v2.frameAgeMs = 80;
                if (v2.frameFresh) {
                    double tx = past.peekFirst() + 0.6 * random.nextDouble() - 0.3;
                    v2.hive.update(Arrays.asList(tag(38, tx + 4, 5, 1.6), tag(41, tx - 4, 5, 1.6)), Robot.Alliance.BLUE);
                }
                simPower = align.turn(ms, v2, 0, 1);
                if (!align.centered) centeredAt = Double.POSITIVE_INFINITY;
                else if (Double.isInfinite(centeredAt)) centeredAt = ms / 1000.0;
            }
            double drive = Math.abs(rate) > 1 ? simPower - Math.copySign(friction, rate)
                    : Math.abs(simPower) > friction ? simPower - Math.copySign(friction, simPower) : 0;
            double previous = rate;
            rate += (degSPerPower * drive - rate) / (1000 * lagS);
            if (previous * rate < 0 && Math.abs(simPower) <= friction) rate = 0; // Friction stops it, never reverses it.
            error -= rate / 1000;
            overshoot = Math.max(overshoot, -Math.signum(startDeg) * error);
        }
        return new double[]{centeredAt, error, overshoot};
    }

    static double simPower;

    // ================================================================ distance filter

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
        s.update(0, true, false, false, false, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.SPINUP && !s.gateOpen && s.waitingFor.equals("flywheel speed"),
                "Hold-to-shoot waits for the flywheel with the gate closed");
        s.update(10, true, false, true, true, true, false, 0);
        s.update(100, true, false, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.SPINUP, "The flywheel must be stable for 150 ms first");
        s.update(180, true, false, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING && s.gateOpen, "Ready: gate opens");
        check(s.transmissionPower > 0, "Gate opening starts with an outward relief pulse");
        s.update(290, true, false, true, true, true, false, 0);
        check(s.transmissionPower == 0, "After relief, nothing pushes into the moving gate");
        s.update(440, true, false, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.FEEDING && s.intakePower == ShotSequencerV2.INWARD_INTAKE
                && s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION, "Then it feeds inward");
        s.update(450, false, false, true, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.IDLE && !s.gateOpen && s.transmissionPower == 0, "Release closes the gate");

        // Adjustable reversal (2026-12-04): defaults from Robot.java, feeding waits for it to finish.
        s = new ShotSequencerV2();
        near(s.reliefMs, Robot.GATE_RELIEF_MS, 0, "Reversal time starts at Robot.GATE_RELIEF_MS");
        near(s.reliefPower, Robot.GATE_RELIEF_POWER, 0, "Reversal power starts at Robot.GATE_RELIEF_POWER");
        check(Robot.GATE_RELIEF_MS == 100 && Robot.GATE_RELIEF_POWER == 1.0, "Default reversal: 100 ms at 1.00 power (team 2026-12-04)");
        s.reliefMs = 400; s.reliefPower = 0.5;
        s.update(0, true, true, false, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING, "Force shot opens the gate");
        near(s.transmissionPower, -Math.signum(ShotSequencerV2.INWARD_TRANSMISSION) * 0.5, 1e-12, "Reversal at the tuned power");
        s.update(300, true, true, false, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING && s.transmissionPower > 0,
                "A 400 ms reversal keeps backing off past the 250 ms gate wait");
        s.update(410, true, true, false, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.FEEDING && s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION,
                "Feeding starts only after the reversal ends");
        s = new ShotSequencerV2();
        s.reliefMs = 350;
        s.update(0, false, false, false, false, true, true, -1); // X (manual gate) with intake inward
        check(s.transmissionPower > 0, "X shooting also starts with the reversal");
        s.update(300, false, false, false, false, true, true, -1);
        check(s.transmissionPower > 0, "...for the whole tuned time");
        s.update(360, false, false, false, false, true, true, -1);
        near(s.transmissionPower, ShotSequencerV2.INWARD_TRANSMISSION, 0, "...then feeds inward");
        near(s.intakePower, -1, 0, "...with the intake inward again once the reversal is over");

        // Intake waits for the reversal and the gate (2026-12-05 logs: it squeezed balls and stalled).
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, true, true, -1);
        near(s.intakePower, 0, 0, "X shooting: intake holds during the reversal");
        s.update(200, false, false, false, false, true, true, -1);
        near(s.intakePower, 0, 0, "X shooting: intake holds until the gate is open (250 ms)");
        s.update(260, false, false, false, false, true, true, -1);
        near(s.intakePower, -1, 0, "X shooting: intake feeds once the gate is open");
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, true, true, Robot.INTAKE_POWER);
        near(s.intakePower, Robot.INTAKE_POWER, 0, "Ejecting (outward) is never held");
        s = new ShotSequencerV2();
        s.update(0, true, true, false, true, true, false, -1);
        near(s.intakePower, 0, 0, "Hold-to-shoot: intake holds while the gate opens");
        ShotSequencerV2.HOLD_INTAKE_WHILE_GATE_OPENS = false;
        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, true, true, -1);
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
        s.update(0, true, true, false, true, true, false, 0);
        check(s.phase == ShotSequencerV2.Phase.GATE_OPENING, "Force shot opens once near speed");

        s = new ShotSequencerV2();
        s.update(0, true, false, true, true, false, true, -1);
        check(!s.gateOpen && s.transmissionPower == 0 && s.intakePower == -1, "No gate calibration: no gate, no transmission");

        s = new ShotSequencerV2();
        s.update(0, false, false, false, false, true, false, -1);
        check(s.transmissionPower == ShotSequencerV2.INWARD_TRANSMISSION, "Manual intake stacks balls against the closed gate");
        s.update(10, false, false, false, false, true, true, -1);
        check(s.gateOpen && s.transmissionPower > 0, "Manual gate open gets the relief pulse too");
        s.update(150, false, false, false, false, true, true, -1);
        check(s.transmissionPower == 0, "Manual feed waits for the gate to finish moving");
        s.update(300, false, false, false, false, true, true, -1);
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
        double[] measuredRpm = {3200};
        double[] power = {Double.NaN};
        RobotV2 v2 = new RobotV2();
        v2.robot.shooterClockMs = () -> 0; // Deterministic controller timing.
        // Dual-motor change (2026-12-17): the flywheel runs on the software controller; any hub
        // velocity/PIDF call fails this proxy.
        v2.robot.shooter = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getVelocity")) return measuredRpm[0] * Robot.SHOOTER_TICKS_PER_REV / 60;
                    if (method.getName().equals("setPower")) { power[0] = (double) args[0]; return null; }
                    throw new AssertionError("Unexpected shooter call: " + method.getName());
                });
        v2.setShooterTune(BioBuzzTeleOpV2.SHOOTER_P, BioBuzzTeleOpV2.SHOOTER_REFERENCE_F);
        near(v2.robot.shooterHubP, Robot.V2_TELEOP_SHOOTER_P, 0, "V2 TeleOp installs its P immediately");
        near(v2.robot.shooterHubF, Robot.V2_TELEOP_SHOOTER_F, 0, "Before a voltage reading the measured reference F is applied");
        v2.batteryVolts = 12.0;
        v2.setShooterTune(BioBuzzTeleOpV2.SHOOTER_P, BioBuzzTeleOpV2.SHOOTER_REFERENCE_F);
        near(v2.appliedF, Robot.V2_TELEOP_SHOOTER_F * 13.3 / 12, 1e-9, "Measured TeleOp F is normalized to 13.3 V");
        near(v2.robot.shooterHubF, v2.appliedF, 1e-9, "The controller uses the same voltage-compensated F");
        near(v2.robot.batteryVolts, 12.0, 0, "...and the battery reading (kS compensation)");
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
            measuredRpm[0] = point[1];
            v2.runShooter(true, 0, Double.NaN);
            near(v2.robot.flywheel.targetRpm, point[1], 1e-8,
                    "V2 sends the shared calibrated/interpolated RPM to the flywheel controller");
            near(power[0], FlywheelController.feedforward(point[1], v2.robot.shooterHubF, 0), 1e-9,
                    "...which holds the motor at the feedforward once at speed");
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
        s.update(0, false, false, true, true, true, false, 0);
        s.update(75, false, false, true, true, true, false, 0);
        check(!s.speedStable, "A brief visit to the RPM band is not stable");
        s.update(150, false, false, true, true, true, false, 0);
        check(s.speedStable && s.ready, "150 ms continuously in band is ready");
        s.resetSpeedReadiness();
        s.update(160, false, false, true, true, true, false, 0);
        check(!s.speedStable, "A 1-RPM setpoint edit must requalify readiness");
        s.update(310, false, false, true, true, true, false, 0);
        check(s.speedStable, "The edited target gets its own stable interval");
        s.update(320, false, false, false, true, true, true, -1);
        check(!s.speedStable && s.gateOpen, "Leaving the band resets readiness without blocking manual X");
        s.update(580, false, false, false, true, true, true, -1);
        near(s.transmissionPower, ShotSequencerV2.INWARD_TRANSMISSION, 0,
                "Manual feed remains available outside the calibration band");
        s = new ShotSequencerV2();
        s.update(0, false, false, true, true, true, false, 0);
        s.update(500, false, false, true, true, true, false, 0);
        check(!s.speedStable, "A long gap between samples cannot claim continuous speed stability");
    }

    static final class FakeHardware implements BioBuzzAutoMechanisms.Hardware {
        boolean feeding, finished;
        @Override public BioBuzzAutoMechanisms.Observation observe() {
            return new BioBuzzAutoMechanisms.Observation(false, 0, true);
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

    /** Field geometry, HIVE CELL selection with hysteresis, and odometry shot distance fallback. */
    static void fieldGeometryAndCellChoice() {
        double hx = RobotV2.hiveXIn(), farY = RobotV2.cellYIn(true);
        near(RobotV2.fieldCenterIn(), 70.5, 1e-9, "Field center for a 141 in field");
        near(hx - RobotV2.fieldCenterIn(), -12.75 + org.firstinspires.ftc.teamcode.FieldGeometry.HIVE_X_MEASURED_OFFSET_IN, 1e-9,
                "Our HIVE is half of the official 25.5 in from center, on the -x side, plus the measured x correction");
        near(hx, 56.3, 0.05, "Measured 2026-11-28: our HIVE (far tags' center) at x = 56.3");
        near(farY - RobotV2.cellYIn(false), 18.84, 1e-9, "The two CELLS are the official 18.84 in apart");

        // The CELL on the robot's half: START half -> near CELL, far half -> far CELL, with hysteresis.
        for (Robot.Alliance alliance : Robot.Alliance.values()) {
            RobotV2 v2 = new RobotV2();
            v2.setPose(54.67, 8.16, Math.toRadians(270), 0, true); // AutoPath START
            v2.setAlliance(alliance);
            v2.chooseAimCell();
            check(!v2.aimFarCell, alliance + ": in the START half distance targets the near CELL of our HIVE");
            v2.setPose(59.3, RobotV2.fieldCenterIn() + 2, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(!v2.aimFarCell, alliance + ": just past the center line it does not flicker to the far CELL");
            v2.setPose(59.3, 124.8, Math.toRadians(90), 0, true); // Spot 2
            v2.chooseAimCell();
            check(v2.aimFarCell, alliance + ": in the far half it targets the far CELL");
            v2.setPose(59.3, RobotV2.fieldCenterIn() - 2, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(v2.aimFarCell, alliance + ": hysteresis keeps the far CELL just past center");
            v2.setPose(59.3, 30, Math.toRadians(90), 0, true);
            v2.chooseAimCell();
            check(!v2.aimFarCell, alliance + ": back in the START half it returns to the near CELL");
        }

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
}
