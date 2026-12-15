package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.FlowerLever;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * V2 competition TeleOp with the original one-person gamepad 1 controls:
 *  - RT/LT intake in/out, A shooter toggle, X gate toggle, Y auto-aim toggle, B center
 *  - hold LB + tap D-pad left/right: shooting feed (transmission) speed -/+0.05 (shown on telemetry)
 *  - right stick X steers the chassis; with auto-aim ON a D-pad left/right TAP nudges the aim
 *    2 deg (kept until BACK or a re-localize); with auto-aim OFF held D-pad left/right jogs the turret
 *  - D-pad up/down trims 10 RPM (LB = 1 RPM), RB toggles flower, LB enables slow drive
 *  - left stick click freezes/unfreezes table RPM for calibration; while frozen, right stick click
 *    logs a point; otherwise right stick click re-localizes at the park corner (2026-11-14)
 *  - Back zeros turret (pointing BACKWARD) during INIT; after START it only clears RPM trim
 *  - turret aims purely from odometry at the fixed HIVE position (FieldAimV2 odometry-only);
 *    shot distance is the odometry range too (no Limelight since 2026-11-23). Turret zero is
 *    carried over from AutoPath.
 *  - RPM from a filtered distance; voltage-compensated F
 *  - rumble on gamepad 1 when ready to shoot; loop time on telemetry
 */
public abstract class BioBuzzTeleOpV2 extends LinearOpMode {

    static final double SLOW_MODE_SCALE = 0.4;
    static final double STICK_DEADBAND = 0.1;
    static final double TURRET_JOG_POWER = 0.375; // Matches the original TeleOp (was 0.15).
    /** X opens the gate only when the flywheel is this close to its target (closing always works). */
    static final double GATE_OPEN_RPM = 50.0;
    static final double TELEMETRY_PERIOD_MS = 100;
    // Edit these in Robot.java (V2_TELEOP_SHOOTER_P/F): Flywheel Tuning starts from the same F.
    static final double SHOOTER_P = Robot.V2_TELEOP_SHOOTER_P;
    static final double SHOOTER_REFERENCE_F = Robot.V2_TELEOP_SHOOTER_F;
    /**
     * READY window. The shooter encoder reads speed in 42.9 RPM steps (Robot.SHOOTER_RPM_STEP), so a
     * +/-10 window could never be met at some targets (3226 or 3235: the nearest readings are 11-22 RPM
     * away) and READY/rumble never came. +/-25 always contains at least one reading step (2026-11-28).
     */
    static final double SHOOTER_READY_TOLERANCE_RPM = 25.0;

    protected abstract Robot.Alliance teleOpAlliance();

    /**
     * true = hold the transmission between balls until the flywheel is back within the feed threshold
     * (more than Robot.FEED_BOOST_ENTER_RPM below target, until within FEED_BOOST_EXIT_RPM, or more than
     * FEED_OVERSPEED_RPM above). The "Feed Wait" TeleOps return true; the normal ones keep it off.
     */
    protected boolean feedWaitForFlywheel() {
        return false;
    }

    @Override
    public final void runOpMode() {
        // Set per OpMode (static flag) and put back on exit, so the two versions never leak into each other.
        boolean previousFeedWait = Robot.FEED_WAIT_FOR_FLYWHEEL;
        Robot.FEED_WAIT_FOR_FLYWHEEL = feedWaitForFlywheel();
        try {
            runTeleOp();
        } finally {
            Robot.FEED_WAIT_FOR_FLYWHEEL = previousFeedWait;
        }
    }

    private void runTeleOp() {
        Gamepad operator = gamepad1;
        RobotV2 v2 = new RobotV2();
        v2.initTeleOp(hardwareMap);
        v2.setShooterTune(SHOOTER_P, SHOOTER_REFERENCE_F);
        v2.atSpeedToleranceRpm = SHOOTER_READY_TOLERANCE_RPM;
        Robot robot = v2.robot;
        FlowerLever flower = FlowerLever.map(hardwareMap); // flowerLeft + flowerRight (mirrored)
        flower.setDeployed(false); // Flower OFF as soon as INIT is pressed.
        v2.setAlliance(teleOpAlliance());
        Robot.lastAlliance = teleOpAlliance();
        telemetry.setMsTransmissionInterval(100);

        ShotSequencerV2 sequencer = new ShotSequencerV2();
        ShooterCalibrationV2 calibration = new ShooterCalibrationV2();
        ShotLoggerV2 logger = new ShotLoggerV2();
        ShotTraceV2 shotTrace = ShotTraceV2.open(); // Per-loop flywheel/feed CSV while the shooter is on.
        boolean autoAim = true;
        boolean turretLocked = false; // Touchpad toggle: turret held at its starting position (encoder 0).
        double shootFeedPower = Robot.TRANSMISSION_SHOOT_POWER; // LB + D-pad left/right adjusts it.
        ShootingToggle shooting = new ShootingToggle();
        FeedJamGuardV2 jamGuard = new FeedJamGuardV2();
        boolean flowerOn = false;
        boolean wasReady = false;
        double lastTelemetryMs = Double.NEGATIVE_INFINITY;

        // ================================================================ INIT
        while (opModeInInit()) {
            v2.beginLoop();
            v2.readPinpoint();
            v2.readVision();
            v2.readBall();
            if (operator.backWasPressed()) {
                robot.zeroTurret();
                v2.aim.clearTarget();
            }
            flower.refresh();
            if (RobotV2.nowMs() - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
                lastTelemetryMs = RobotV2.nowMs();
                telemetry.addLine("===== BIOBUZZ V2 INIT =====");
                telemetry.addData("Alliance", "%s (fixed by selected TeleOp)", robot.alliance);
                telemetry.addData("Controls", "original one-person layout (gamepad 1)");
                telemetry.addData("Turret zero", "%s; to re-zero: point turret BACKWARD, gamepad 1 BACK",
                        v2.turretZeroSource);
                v2.addTelemetry(telemetry);
                robot.addGateTelemetry(telemetry);
                telemetry.update();
            }
        }

        // ================================================================ MAIN
        try {
            if (opModeIsActive()) flower.setDeployed(false);
            while (opModeIsActive()) {
                double now = RobotV2.nowMs();
                v2.beginLoop();
                v2.readPinpoint();
                v2.readVision();
                v2.readBall();
                v2.updateShotDistance();

                // ---------------- flower lever (gamepad 1 RB)
                if (operator.rightBumperWasPressed()) {
                    flowerOn = !flowerOn;
                    flower.setDeployed(flowerOn);
                }
                flower.refresh();

                // ---------------- driver 1: drive + hold-to-run intake (hold RT in / hold LT out)
                double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
                robot.drive(-gamepad1.left_stick_y * scale, gamepad1.left_stick_x * scale,
                        gamepad1.right_stick_x * scale);
                double heldIntake = intakePower(operator);

                // RT/LT belong exclusively to intake in the original one-person layout.
                if (operator.aWasPressed()) robot.shooterOn = !robot.shooterOn;
                boolean trimUp = operator.dpadUpWasPressed();
                boolean trimDown = operator.dpadDownWasPressed();
                boolean resetTrim = operator.backWasPressed();
                boolean toggleCalibration = operator.leftStickButtonWasPressed();
                if (toggleCalibration) calibration.toggle(Robot.rpmForDistance(v2.shotDistanceM));
                if (resetTrim) { calibration.resetTrim(); v2.aim.aimTrimDeg = 0; } // BACK also clears the aim nudge.
                else calibration.adjust(trimUp, trimDown, operator.left_bumper);
                if (trimUp != trimDown || resetTrim || toggleCalibration) sequencer.resetSpeedReadiness();

                // ---------------- turret (right stick remains chassis steering)
                if (operator.yWasPressed()) autoAim = !autoAim;
                // Touchpad (PS4/PS5 controllers): toggle the turret lock at its starting position.
                if (operator.touchpadWasPressed()) {
                    turretLocked = toggledTurretLock(turretLocked, true);
                    operator.rumbleBlips(turretLocked ? 1 : 2); // 1 blip = locked, 2 = back to aiming.
                }
                boolean centerTurret = turretCentered(operator.b, turretLocked);
                boolean nudgeLeft = operator.dpadLeftWasPressed(), nudgeRight = operator.dpadRightWasPressed();
                boolean feedSpeedMode = operator.left_bumper;
                if (feedSpeedMode) {
                    // Hold LB: D-pad left/right taps change the shooting feed (transmission) speed by 0.05.
                    shootFeedPower = adjustedShootFeedPower(shootFeedPower, nudgeLeft, nudgeRight);
                    v2.driveTurret(autoAim, centerTurret, 0); // No aim nudge or jog while LB is held.
                } else if (autoAim) {
                    // Auto-aim on: a D-pad left/right TAP shifts the aim 2 deg and keeps it (like Meta^Infinity).
                    v2.aim.aimTrimDeg = nudgedAimTrim(v2.aim.aimTrimDeg, nudgeLeft, nudgeRight);
                    v2.driveTurret(true, centerTurret, 0);
                } else {
                    // Auto-aim off (Y): held D-pad left/right jogs the turret as before.
                    double manual = manualTurretPower(operator);
                    boolean manualActive = Math.abs(manual) > STICK_DEADBAND;
                    v2.driveTurret(false, centerTurret, manualActive ? manual : 0);
                }

                // ---------------- gamepad 2 (optional, tuning): reversal before shots
                // D-pad up/down: reversal time -/+25 ms; D-pad left/right: reversal power -/+0.05;
                // BACK: back to Robot.java. Live only: copy the telemetry line into Robot.java.
                sequencer.reliefMs = adjustedReliefMs(sequencer.reliefMs,
                        gamepad2.dpadDownWasPressed(), gamepad2.dpadUpWasPressed());
                sequencer.reliefPower = adjustedReliefPower(sequencer.reliefPower,
                        gamepad2.dpadLeftWasPressed(), gamepad2.dpadRightWasPressed());
                if (gamepad2.backWasPressed()) {
                    sequencer.reliefMs = Robot.GATE_RELIEF_MS;
                    sequencer.reliefPower = Robot.GATE_RELIEF_POWER;
                }

                // ---------------- shooter speed
                v2.refreshVoltage();
                v2.runShooter(robot.shooterOn, calibration.trimRpm, calibration.baseRpmOverride());
                if (operator.rightStickButtonWasPressed()) {
                    if (!calibration.enabled()) {
                        // Not calibrating: right stick click re-localizes at the park corner.
                        // One long rumble = re-localized; two short blips = refused (reason on telemetry).
                        if (v2.relocalizeAtParkCorner()) operator.rumble(300);
                        else operator.rumbleBlips(2);
                    } else if (!Double.isFinite(v2.shotDistanceM)) {
                        logger.lastMessage = "Point not logged: need a valid odometry pose (shot distance)";
                    } else {
                        logger.log(v2);
                    }
                }

                // ---------------- X shooting sequence: gate open + intake in + purple LED
                if (operator.xWasPressed()) {
                    shooting.press(robot.shooterOn, robot.gateCalibrated(), v2.commandedRpm(), robot.shooterRpm());
                }
                // While shooting the intake feeds inward; otherwise RT/LT run it while held.
                double driverIntake = shooting.intakePower(heldIntake);
                v2.shootingIndicator = shooting.active;
                v2.refreshLed();
                sequencer.update(now, false, false, v2.atSpeed(), v2.nearSpeed(), v2.aimed(),
                        robot.gateCalibrated(), shooting.active, driverIntake);
                if (robot.gateCalibrated()) {
                    robot.gateOpen = sequencer.gateOpen;
                    robot.gateController.commandSaved(sequencer.gateOpen);
                } else {
                    robot.gateOpen = false;
                }
                // No ball-hold intake any more (removed 2026-12-05): RT/LT released = intake off.
                double intakeCmd = sequencer.intakePower;
                // RT collecting (gate closed, not shooting): intake and transmission at the collect
                // powers (1.0 / 0.7), switching to the ball-seen powers once the ball sensor sees a ball.
                intakeCmd = collectPower(intakeCmd, Robot.INTAKE_COLLECT_POWER, Robot.INTAKE_BALL_SEEN_POWER,
                        robot.ballPresent, heldIntake, shooting.active, sequencer.gateOpen);
                double transmissionCmd = rtIntakeTransmission(sequencer.transmissionPower, heldIntake,
                        sequencer.gateOpen, robot.ballPresent);
                transmissionCmd = collectPower(transmissionCmd, Robot.TRANSMISSION_COLLECT_POWER,
                        Robot.TRANSMISSION_BALL_SEEN_POWER, robot.ballPresent, heldIntake, shooting.active,
                        sequencer.gateOpen);
                // Shooting: feed at the shooting power, but hold the next ball while the flywheel
                // recovers from the last one or overshoots, so every ball leaves at the same speed.
                transmissionCmd = Robot.shootingFeedTransmission(transmissionCmd, sequencer.gateOpen
                        && Math.signum(transmissionCmd) == Math.signum(ShotSequencerV2.INWARD_TRANSMISSION), shootFeedPower,
                        robot.feedShouldWait());
                // Jam guard: a ball wedged in the flywheel -> stop the intake, back the transmission off,
                // wait for the flywheel to recover, then keep feeding (FeedJamGuardV2).
                jamGuard.update(now, shooting.active && sequencer.gateOpen,
                        Math.signum(transmissionCmd) == Math.signum(ShotSequencerV2.INWARD_TRANSMISSION),
                        robot.shooterRpm(), v2.commandedRpm());
                intakeCmd = jamGuard.intake(intakeCmd);
                transmissionCmd = jamGuard.transmission(transmissionCmd, now);
                robot.intake.setPower(intakeCmd);
                robot.transmission.setPower(transmissionCmd);
                shotTrace.loop(v2, shooting.active, sequencer, transmissionCmd, shootFeedPower, intakeCmd,
                        jamGuard.jammed);

                boolean readyNow = robot.shooterOn && sequencer.ready && robot.gateCalibrated();
                if (readyNow && !wasReady) operator.rumble(200);
                wasReady = readyNow;

                // ---------------- telemetry (throttled so it does not slow the loop)
                if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
                    lastTelemetryMs = now;
                    telemetry.addData("READY", readyNow ? "YES - shoot" : !robot.shooterOn ? "shooter off (A)"
                            : !robot.gateCalibrated() ? "no: gate calibration"
                            : !sequencer.speedStable ? String.format(java.util.Locale.US, "no: speed stability (+/-%.0f RPM for 150 ms)", SHOOTER_READY_TOLERANCE_RPM) : "no: turret aim");
                    telemetry.addData("Shot", "%s; gate %s; auto-aim %s", sequencer.phase,
                            sequencer.gateOpen ? "OPEN" : "CLOSED", autoAim ? "ON" : "OFF");
                    telemetry.addData("Speed stable", "%s (+/-%.0f RPM for %.0f ms); manual X/RT feed",
                            sequencer.speedStable ? "YES" : "NO", SHOOTER_READY_TOLERANCE_RPM, ShotSequencerV2.READY_STABLE_MS);
                    telemetry.addData("Shooting (X)", shooting.active
                            ? "ON: gate open, intake feeding, LED purple (X again stops)"
                            : String.format(java.util.Locale.US, "OFF (X starts it when shooter is within +/-%.0f RPM)", GATE_OPEN_RPM));
                    if (jamGuard.jams > 0 || jamGuard.jammed) {
                        telemetry.addData("Jam guard", "%s%d jam(s) cleared this match",
                                jamGuard.jammed ? "JAM - feed paused, flywheel recovering; " : "", jamGuard.jams);
                    }
                    telemetry.addData("Intake", "%s (hold RT in, hold LT out)",
                            driverIntake < 0 ? "IN" : driverIntake > 0 ? "OUT" : "OFF");
                    telemetry.addData("Calibration", calibration.enabled()
                            ? "ON: fixed table RPM (left stick click exits)" : "OFF: following distance table");
                    telemetry.addData("RPM trim controls", "Up/Down +/-10; LB+Up/Down +/-1; BACK clears");
                    telemetry.addData("Shoot feed speed", "%.2f (LB + D-pad left/right -/+%.2f)%s", shootFeedPower, SHOOT_FEED_STEP,
                            Robot.FEED_WAIT_FOR_FLYWHEEL ? (robot.feedShouldWait() && sequencer.gateOpen
                                    ? "; WAITING for flywheel" : "; waits for flywheel between balls") : "");
                    telemetry.addData("Shot reversal", "%.0f ms at %.2f (gamepad 2: D-pad up/down time, left/right power, BACK resets)%s",
                            sequencer.reliefMs, sequencer.reliefPower,
                            sequencer.reliefMs != Robot.GATE_RELIEF_MS || sequencer.reliefPower != Robot.GATE_RELIEF_POWER
                                    ? String.format(java.util.Locale.US, " | save: GATE_RELIEF_MS = %.0f; GATE_RELIEF_POWER = %.2f;",
                                    sequencer.reliefMs, sequencer.reliefPower) : "");
                    telemetry.addData("Shot table log", logger.lastMessage);
                    telemetry.addData("Shot trace", "%s (%d rows)", shotTrace.fileName, shotTrace.rows);
                    telemetry.addData("Turret lock", turretLocked
                            ? "LOCKED at the starting position (touchpad to unlock)" : "off (touchpad to lock at the starting position)");
                    v2.addTelemetry(telemetry);
                    telemetry.addData("Pollen", robot.ballPresent ? "present (%.1f cm)" : "none (%.1f cm)",
                            robot.ballDistanceCm);
                    telemetry.addData("Flower", "%s (left %.4f / right %.4f); %s", flowerOn ? "ON" : "OFF",
                            FlowerLever.leftPosition(flowerOn), FlowerLever.rightPosition(flowerOn),
                            flower.hardwareStatus());
                    telemetry.update();
                }
            }
        } finally {
            robot.stop();
            if (v2.cameraLog != null) v2.cameraLog.close();
            shotTrace.close();
        }
    }

    /**
     * RT intake with the gate closed: once the ball sensor sees a ball, the transmission slows to
     * Robot.TRANSMISSION_BALL_SEEN_POWER (0.5), same direction (the intake roller keeps running).
     * Everything else (LT, X shooting, an open gate) is unchanged.
     */
    static double rtIntakeTransmission(double transmission, double heldIntake, boolean gateOpen, boolean ballPresent) {
        if (heldIntake < 0 && !gateOpen && ballPresent && transmission != 0) {
            return Math.signum(transmission) * Robot.TRANSMISSION_BALL_SEEN_POWER;
        }
        return transmission;
    }

    /**
     * RT collecting with the gate closed and not shooting: runs at collectPower, or at ballSeenPower
     * once the ball sensor sees a ball, in the same direction. LT eject, X shooting and an open gate
     * are unchanged. The Collect Power Tuner OpMode uses this same rule.
     */
    public static double collectPower(double power, double collectPower, double ballSeenPower, boolean ballPresent,
                                      double heldIntake, boolean shooting, boolean gateOpen) {
        if (heldIntake >= 0 || shooting || gateOpen) return power;
        return Robot.collectingPower(power, collectPower, ballSeenPower, ballPresent);
    }

    /** Hold-to-run intake: hold RT to run inward, hold LT to run outward (RT wins if both). */
    static double intakePower(Gamepad pad) {
        return pad.right_trigger > 0.2 ? -Robot.INTAKE_POWER
                : pad.left_trigger > 0.2 ? Robot.INTAKE_POWER : 0;
    }

    /**
     * X toggles the whole shooting sequence: first press opens the gate, runs the intake inward
     * and turns the LED purple; second press stops all of it. It starts only with a calibrated gate
     * and the flywheel on and within GATE_OPEN_RPM of target; stopping always works.
     */
    static final class ShootingToggle {
        boolean active;

        /** @return true if the sequence started or stopped. */
        boolean press(boolean shooterOn, boolean gateCalibrated, double targetRpm, double currentRpm) {
            if (active) {
                active = false;
                return true;
            }
            if (gateCalibrated && gateToggleAllowed(false, shooterOn, targetRpm, currentRpm)) {
                active = true;
                return true;
            }
            return false;
        }

        /** While shooting the intake runs inward regardless of the RT/LT toggle. */
        double intakePower(double toggledIntake) {
            return active ? -Robot.INTAKE_POWER : toggledIntake;
        }
    }

    /** Matches the original TeleOp: X always closes, but opens only within GATE_OPEN_RPM of target. */
    static boolean gateToggleAllowed(boolean gateOpen, boolean shooterOn, double targetRpm, double currentRpm) {
        return gateOpen || (shooterOn && Double.isFinite(targetRpm) && targetRpm > 0
                && Double.isFinite(currentRpm) && Math.abs(currentRpm - targetRpm) <= GATE_OPEN_RPM);
    }

    /** Shooting feed (transmission) speed step for LB + D-pad left/right, and its limits. */
    static final double SHOOT_FEED_STEP = 0.05;
    static final double SHOOT_FEED_MIN = 0.05, SHOOT_FEED_MAX = 1.0;

    /** LB + D-pad right = faster, LB + D-pad left = slower, clamped to [0.05, 1.0]. */
    /** Gamepad 2 D-pad up/down: reversal time +/- Robot.GATE_RELIEF_MS_STEP, 0..GATE_RELIEF_MAX_MS. */
    static double adjustedReliefMs(double ms, boolean shorterTap, boolean longerTap) {
        double v = ms + (longerTap ? Robot.GATE_RELIEF_MS_STEP : 0) - (shorterTap ? Robot.GATE_RELIEF_MS_STEP : 0);
        return Math.max(0, Math.min(Robot.GATE_RELIEF_MAX_MS, Math.round(v)));
    }

    /** Gamepad 2 D-pad left/right: reversal power +/- Robot.GATE_RELIEF_POWER_STEP, 0..1. */
    static double adjustedReliefPower(double power, boolean weakerTap, boolean strongerTap) {
        double v = power + (strongerTap ? Robot.GATE_RELIEF_POWER_STEP : 0) - (weakerTap ? Robot.GATE_RELIEF_POWER_STEP : 0);
        v = Math.round(v * 100) / 100.0;
        return Math.max(0, Math.min(1, v));
    }

    static double adjustedShootFeedPower(double power, boolean slowerTap, boolean fasterTap) {
        double p = power + (fasterTap ? SHOOT_FEED_STEP : 0) - (slowerTap ? SHOOT_FEED_STEP : 0);
        p = Math.round(p * 100) / 100.0; // Keep clean 0.05 steps.
        return Math.max(SHOOT_FEED_MIN, Math.min(SHOOT_FEED_MAX, p));
    }

    /** Aim nudge per D-pad tap with auto-aim on, degrees (+ = right / clockwise). */
    static final double AIM_NUDGE_DEG = 2.0;

    /** D-pad left taps move the aim left (counterclockwise), right taps move it right. */
    /** Touchpad tap flips the turret lock (team request 2026-12-06). */
    static boolean toggledTurretLock(boolean locked, boolean touchpadTap) {
        return touchpadTap != locked;
    }

    /** The turret goes to its starting position while B is held (as before) or while the lock is on. */
    static boolean turretCentered(boolean bHeld, boolean locked) {
        return bHeld || locked;
    }

    static double nudgedAimTrim(double trimDeg, boolean leftTap, boolean rightTap) {
        double t = Double.isFinite(trimDeg) ? trimDeg : 0;
        return t + (rightTap ? AIM_NUDGE_DEG : 0) - (leftTap ? AIM_NUDGE_DEG : 0);
    }

    static double manualTurretPower(Gamepad pad) {
        int direction = (pad.dpad_right ? 1 : 0) - (pad.dpad_left ? 1 : 0);
        return direction * TURRET_JOG_POWER;
    }
}
