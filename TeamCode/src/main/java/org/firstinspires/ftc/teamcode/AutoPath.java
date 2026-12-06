package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoMechanisms;

import java.util.function.LongSupplier;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** BioBuzz scoring using the field-tested AutoPath route and shared TeleOp mechanisms. */
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {
    // Route segments (all but the two ball pickups). Was 1.0, slowed to 0.70 on 2026-11-10,
    // raised to 0.85 on 2026-11-12 and 0.90 on 2026-11-14. Pickups stay at PICKUP_SPEED_FRACTION.
    // 1.0 since 2026-12-05 (team request: the whole auto has to fit in 30 s).
    static final double SPEED_FRACTION = 1.0;
    // Path 2 drives all the way to point 2 (Pedro's end of path); there is no early-arrival radius.
    // Safety only: if balls or the wall stop the robot first, continue after this long without progress.
    // Time at the wall balls (stall wait, intake pause) cut 30% on 2026-11-13 via WALL_TIME_SCALE.
    // The wall shuffle was removed on 2026-11-14 to save ~1.5 s for the FLOWER.
    // Halved again on 2026-11-29 (team request: 0.7 -> 0.35 s for each wait at the wall balls).
    static final double WALL_TIME_SCALE = 0.35;
    static final long WALL_STALL_NS = Math.round(1_000_000_000L * WALL_TIME_SCALE); // was 1 s, then 0.7 s
    static final long WALL_PAUSE_NS = Math.round(1_000_000_000L * WALL_TIME_SCALE); // was 1 s, then 0.7 s
    /**
     * Feed window (gate open, balls pushed) for volleys 1 and 3. Run logs of 2026-11-13/14: the
     * ball sensor at the gate last sees a ball 0.3-0.6 s into the window, so 1.25 s keeps 2x margin.
     */
    static final double SHORT_FEED_S = 1.6; // Was 1.25; the slower shooting feed (2026-11-25) spaces the balls.
    /**
     * Volley 2 feeds for this long and stays still this long after feeding. Its 4 s minimum stop was
     * removed on 2026-12-05 (team request): it leaves as soon as the volley and the hold are done.
     * Feed 1.6 s like volleys 1 and 3 since 2026-12-06 (was the full 2.0 s SHOOT_BURST_SECONDS; team: volley 2
     * "a bit slow"). Run logs of 2026-12-05/06: every ball had cleared the gate sensor by 1.23 s in 10 of 11
     * volleys (volley 2: by 0.4-0.9 s).
     */
    static final double VOLLEY2_FEED_S = SHORT_FEED_S;
    /** Fixed flywheel RPM for volley 2 (at the wall) and volley 3 (at the FLOWER), team values 2026-12-06. */
    static final double VOLLEY2_RPM = 3100.0;
    static final double VOLLEY3_RPM = 3090.0;
    static final long VOLLEY2_HOLD_AFTER_NS = 500_000_000L;
    /** Drive-only stand-in for volley 2 (~spin-up/gate + 1.6 s feed + 0.5 s hold). */
    static final long SECOND_SHOT_PAUSE_NS = 2_600_000_000L;
    private static final double FLOWER_ARRIVAL_IN = 1.0;
    private static final double APPROACH_PROGRESS_IN = 0.25;
    /**
     * The FLOWER physically stops the robot near y = 127.5 (logs), short of POINT_7, so path 7 ends by
     * stalling: after 1 s with no progress the drive stops and the robot stays there, still shooting.
     */
    static final long FLOWER_STALL_NS = 1_000_000_000L;
    /*
     * Ending since 2026-12-05 (team route): after volley 2 the gate closes (no more continuous shooting).
     * Since 2026-12-06 (team route): after path 5 the robot drives straight forward into the wall and shoots
     * volley 2 there at a fixed 3100 RPM, drives back to the end of path 5, then paths 6-7 + the FLOWER
     * shuffle collect and volley 3 is fired right at the FLOWER at a fixed 3090 RPM (path 13 removed). Then path 14
     * parks. Before: shooting stayed on from volley 2 to the end and volley 3 was fired at the FLOWER.
     */
    /**
     * Park (path 14) starts by this many seconds after START so part of the robot is in the zone by 30 s.
     * Path 14 is ~54 in (~2.4 s at 100%; unchanged by the 2026-12-05 end-point move), plus margin.
     */
    static final double PARK_LEAVE_BY_S = 26.7;
    /**
     * Volley 3 fits before PARK_LEAVE_BY_S: its feed is SHORT_FEED_S, shortened if time is short, and it is
     * skipped below VOLLEY3_MIN_FEED_S. Before feeding it needs at least VOLLEY3_MIN_SPINUP_S to be ready
     * (aimed, flywheel stable) plus VOLLEY3_GATE_S for the gate to open; it ends VOLLEY3_END_MARGIN_S before
     * the park. The FLOWER pickup (paths 6, 7, shuffle) is cut short when only the smallest volley 3
     * still fits, so the robot shoots from where it is.
     *
     * The spin-up timeout given to the mechanism runs until FEEDING starts, so it must include the gate
     * opening. Before 2026-12-06 it did not, and two run logs show volley 3 skipped with time to spare:
     * with 2.68 s left it got a 0.53 s timeout, was ready at 0.34 s, opened the gate, and the timeout ran
     * out before the feed started.
     */
    static final double VOLLEY3_MIN_FEED_S = 0.6;
    static final double VOLLEY3_MIN_SPINUP_S = 0.6;
    static final double VOLLEY3_GATE_S = Math.max(BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS,
            BioBuzzAutoConfig.GATE_RELIEF_SECONDS) + 0.05; // + one loop
    static final double VOLLEY3_END_MARGIN_S = 0.25;
    static final double VOLLEY3_START_BY_S = PARK_LEAVE_BY_S - VOLLEY3_MIN_FEED_S - VOLLEY3_MIN_SPINUP_S
            - VOLLEY3_GATE_S - VOLLEY3_END_MARGIN_S;
    /** Drive-only stand-in for volley 3. */
    private static final long VOLLEY3_DRIVE_ONLY_PAUSE_NS = 2_000_000_000L;
    // FLOWER shuffle: once path 7 stops at the FLOWER, five short moves (heading held, pickup speed,
    // still shooting) so the intake picks up every ball there. Team-tweaked route of 2026-11-29: each
    // waypoint is the visualizer point's offset from the path 7 end point (46.4542, 139.1063), kept
    // robot-relative {right, forward} inches and applied from where the robot ACTUALLY stopped (the
    // FLOWER stops it near y = 127.5, short of the visualizer points). Was 1.5 in right/left/back + 1 in push.
    static final String[] FLOWER_SHUFFLE_NAMES = {"right", "left", "center", "back", "push"};
    static final double[][] FLOWER_SHUFFLE_STEPS_IN = {
            {1.9983, 0.1339},   // right  (48.4525, 139.2402)
            {0.3968, 1.3751},   // left   (46.8510, 140.4814)
            {-0.7642, 0.2079},  // center (45.6900, 139.3142)
            {-0.0469, -0.9746}, // back   (46.4073, 138.1317)
            {0.5816, -0.5478}}; // push   (47.0358, 138.5585)
    // Ends at Pedro's end of path, after this long without 0.25 in of movement, or at the time cap.
    static final long FLOWER_SHUFFLE_STALL_NS = 350_000_000L;
    static final long FLOWER_SHUFFLE_MAX_NS = 1_750_000_000L;
    private static final PoseFactory POSES = PoseFactory.degrees();
    // Front touching the y = 0 wall, facing 270: center is half the robot length (423.17683 mm) out.
    private static final Pose START = POSES.of(54.6728, BioBuzzAutoConfig.ROBOT_LENGTH_IN / 2, 270);
    private static final Pose POINT_1 = POSES.of(7.4387, 15.6441, 270);
    // Team-tweaked 2026-11-29 (was (7.3833, 0.0881)): path 2 aims 3 in short of the old wall point.
    private static final Pose POINT_2 = POSES.of(7.346, 3.0739, -90.4227);
    private static final Pose POINT_3 = POSES.of(7.2845, 15.5174, -89.717);
    private static final Pose POINT_4 = POSES.of(26.4473, 15.5231, -90);
    private static final Pose POINT_5 = POSES.of(59.3283, 124.8302, 90);
    // Team-tweaked 2026-11-29 (was (43.2211, 110.6879) and (42.0231, 139.2817)): the FLOWER pickup lines
    // up with the FLOWER's center (x 46.75 in the route file).
    private static final Pose POINT_6 = POSES.of(46.3331, 112.0792, 90);
    private static final Pose POINT_7 = POSES.of(46.4542, 139.1063, 90);
    /*
     * Volley 2 at the wall (team route 2026-12-06): from the end of path 5 straight forward (heading 90) into
     * the scoring-side wall. The target is 1 in past where the robot's front would touch a 144 in wall, so the
     * approach ends by stalling against the wall (WALL_STALL_NS without progress), wherever the wall really is.
     */
    private static final Pose WALL_SHOT_TARGET = POSES.of(59.3283, 144.0 - BioBuzzAutoConfig.ROBOT_LENGTH_IN / 2 + 1.0, 90);
    // Path 14 parks from wherever volley 3 left the robot at the FLOWER (path 13 removed 2026-12-06).
    // Team-tweaked 2026-12-05: path 14 ends at (9.91, 114.85) (was (9.2179, 122.5973)).
    private static final Pose PATH14_CONTROL = POSES.of(47.1078, 90.981, 0);
    private static final Pose POINT_14 = POSES.of(9.91, 114.85, 90); // Park
    /** Where the visualizer route's FLOWER shuffle ends (path 14's start in the route file). */
    private static final Pose SHUFFLE_END = POSES.of(47.0358, 138.5585, 90);

    /**
     * true = between balls the transmission holds until the flywheel is back within the feed threshold
     * (BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL). "AutoPath Feed Wait" returns true; AutoPath keeps it off.
     */
    protected boolean feedWaitForFlywheel() {
        return false;
    }

    @Override
    public void runOpMode() {
        // Static flag: set for this run and put back on exit so it never leaks into the other version.
        boolean previousFeedWait = BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL;
        BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL = feedWaitForFlywheel();
        try {
            runAuto();
        } finally {
            BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL = previousFeedWait;
        }
    }

    private void runAuto() {
        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        BioBuzzAutoMechanisms mechanisms = new BioBuzzAutoMechanisms();
        FlowerLever flowerLever = null;
        Command route = null;
        Robot.Alliance alliance = Robot.lastAlliance;
        RuntimeException primaryFailure = null;
        AutoRunLog runLog = null;

        try {
            follower.setPose(START);
            if (useMechanisms()) {
                flowerLever = FlowerLever.map(hardwareMap); // flowerLeft + flowerRight (mirrored)
                flowerLever.setDeployed(false); // Flower OFF as soon as INIT is pressed.
                // No Limelight (2026-11-23): with the Pedro pose the turret aims purely from odometry at
                // our HIVE's CELL on the robot's half of the field, and RPM comes from that range.
                mechanisms = BioBuzzAutoMechanisms.initialize(hardwareMap, alliance,
                        () -> -Math.toDegrees(follower.pose().heading()),
                        () -> -Math.toDegrees(follower.velocity().omega),
                        () -> follower.pose().x(),
                        () -> follower.pose().y());
                // A sensor glitch or slow volley is reported and skipped; it never ends the run.
                mechanisms.setFaultTolerant(true);
                mechanisms.manualIntake(false); // Motors idle; robot init already closed the gate.
            }
            while (opModeInInit()) {
                if (useMechanisms()) {
                    if (gamepad1.aWasPressed()) alliance = Robot.Alliance.BLUE;
                    if (gamepad1.bWasPressed()) alliance = Robot.Alliance.RED;
                    if (gamepad1.backWasPressed()) mechanisms.zeroTurret();
                    mechanisms.setAlliance(alliance);
                }
                follower.localizer.update(); // Read only; never run the drive controller in INIT.
                mechanisms.observe();
                if (flowerLever != null) flowerLever.refresh(); // Keep the INIT OFF command powered.
                publish(follower, mechanisms, alliance);
                idle();
            }
            waitForStart();
            if (!opModeIsActive()) return;

            if (useMechanisms()) {
                Robot.lastAlliance = alliance;
                // Like TeleOp: flywheel at calibrated RPM and turret tracking for the whole run,
                // so every volley starts warm and aimed instead of from zero after stopping.
                mechanisms.keepShooterReady(true);
                // Intake roller runs inward from START to the end of the route; the transmission runs only
                // while collecting (wall, FLOWER) and feeding volleys.
                mechanisms.keepIntakeRunning(true);
                // TeleOp starts where this auto ends: hand it the turret zero (pointing backward).
                mechanisms.carryTurretReferenceToTeleOp();
            }
            mechanisms.observe();
            if (flowerLever != null) flowerLever.setDeployed(false);
            route = useMechanisms() ? route(follower, System::nanoTime, mechanisms, flowerLever)
                    : route(follower, System::nanoTime);
            Scheduler.schedule(route);
            if (useMechanisms()) runLog = AutoRunLog.open("alliance,x_in,y_in,heading_deg,turn_rate_cw_dps,path_busy,"
                    + BioBuzzAutoMechanisms.LOG_HEADER);
            if (runLog != null) lastLogName = runLog.fileName;
            while (opModeIsActive() && Scheduler.isScheduled(route)) {
                follower.update();
                mechanisms.update(); // Use the chassis sample from Pedro; no second Pinpoint update.
                Scheduler.execute();
                if (runLog != null) {
                    Pose p = follower.pose();
                    runLog.row(System.nanoTime(), String.format(java.util.Locale.US, "%s,%.2f,%.2f,%.1f,%.1f,%d,%s",
                            alliance, p.x(), p.y(), Math.toDegrees(p.heading()),
                            -Math.toDegrees(follower.velocity().omega), follower.isBusy() ? 1 : 0,
                            mechanisms.logRow()));
                }
                if (flowerLever != null) flowerLever.refresh(); // Re-enable PWM if the hub dropped it.
                publish(follower, mechanisms, alliance);
                idle();
            }
        } catch (RuntimeException error) {
            primaryFailure = error;
            telemetry.addData("AutoPath failure", "%s: %s", error.getClass().getSimpleName(), error.getMessage());
            telemetry.update();
            requestOpModeStop();
            throw error; // Let Driver Station show the original cause, not a cleanup exception.
        } finally {
            if (runLog != null) runLog.close();
            try { stopAll(follower, mechanisms, route, flowerLever); }
            catch (RuntimeException cleanupError) {
                if (primaryFailure != null) primaryFailure.addSuppressed(cleanupError);
                else throw cleanupError;
            }
        }
    }

    private String lastLogName = "starts at START (/sdcard/FIRST/java/src/Datalogs/autopath_*.csv)";

    protected boolean useMechanisms() { return true; }

    private void publish(Follower follower, BioBuzzAutoMechanisms mechanisms, Robot.Alliance alliance) {
        telemetry.addData("Mode", useMechanisms() ? "BioBuzz FTC 2026: shoot + intake" : "Drive only");
        if (useMechanisms()) {
            telemetry.addData("Feed wait", BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL
                    ? "ON: transmission pauses until the flywheel is back at speed" : "off");
        }
        if (useMechanisms()) {
            telemetry.addData("Alliance", "%s (INIT: A blue / B red; same path and aim for both)", alliance);
            telemetry.addData("Turret zero", "INIT: point turret straight BACKWARD (%.0f deg), then BACK to zero",
                    BioBuzzAutoConfig.TURRET_ZERO_DIRECTION_DEG);
            telemetry.addData("Mechanisms", mechanisms.state());
            telemetry.addData("Shooter / aiming / gate", mechanisms.diagnostics());
            telemetry.addData("Feed RPM: start / target / minimum", mechanisms.feedRpmTelemetry());
            telemetry.addData("Mechanism failure", mechanisms.failure().isEmpty() ? "none" : mechanisms.failure());
            telemetry.addData("Mechanism warning", mechanisms.warning().isEmpty() ? "none" : mechanisms.warning());
            telemetry.addData("Run log", lastLogName);
        }
        Pose pose = follower.pose();
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        if (follower.currentPath() != null) telemetry.addData("Distance remaining (in)", "%.2f", follower.distanceToEndpoint());
        telemetry.update();
    }

    static Command route(Follower follower, LongSupplier clock) {
        return route(follower, clock, null);
    }

    static Command route(Follower follower, LongSupplier clock, BioBuzzAutoMechanisms mechanisms) {
        return route(follower, clock, mechanisms, null);
    }

    static Command route(Follower follower, LongSupplier clock, BioBuzzAutoMechanisms mechanisms, FlowerLever flowerLever) {
        // Every segment runs at SPEED_FRACTION (100%) except the ones that drive into something: path 2 (into the
        // wall balls), the drive into the wall for volley 2, and path 7 (FLOWER intake). Drive-only uses the same speeds so it rehearses the run.
        Approach wall = new Approach(POINT_2, 0, WALL_STALL_NS);
        Approach flower = new Approach(POINT_7, FLOWER_ARRIVAL_IN, FLOWER_STALL_NS);
        Command wallPickup = sequential(
                follow(follower, atRouteSpeed(path1())),
                approach(follower, clock, atPickupSpeed(path2()), wall, true));
        Command toSecondShot = sequential(
                follow(follower, atRouteSpeed(path3())),
                follow(follower, atRouteSpeed(path4())),
                follow(follower, atRouteSpeed(path5())));
        Approach wallShot = new Approach(WALL_SHOT_TARGET, 0, WALL_STALL_NS);
        if (mechanisms == null) return sequential(
                wallPickup, pauseDrive(follower, clock, WALL_PAUSE_NS),
                toSecondShot, toWallShot(follower, clock, wallShot), pauseDrive(follower, clock, SECOND_SHOT_PAUSE_NS),
                backToSecondShot(follower),
                follow(follower, atRouteSpeed(path6())),
                approach(follower, clock, atPickupSpeed(path7()), flower, false),
                flowerShuffle(follower, clock),
                pauseDrive(follower, clock, VOLLEY3_DRIVE_ONLY_PAUSE_NS), // Volley 3 stand-in, at the FLOWER.
                park(follower, clock));
        // Volley 2 against the wall at a fixed 3100 RPM; still for 0.5 s after feeding (no minimum stop).
        // Its gate closes afterwards (no continuous shooting since 2026-12-05).
        Command volley2 = stoppedShot(follower, clock, mechanisms, BioBuzzAutoConfig.STAGED_BALL_COUNT,
                VOLLEY2_FEED_S, 0, VOLLEY2_HOLD_AFTER_NS, VOLLEY2_RPM);
        // The flower lever stays OFF through path 6 and deploys right before path 7; cleanup retracts it.
        // Path 7 and the shuffle collect (intake + transmission) so volley 3 has balls.
        Command flowerPickup = sequential(
                follow(follower, atRouteSpeed(path6())),
                instant(() -> { if (flowerLever != null) flowerLever.setDeployed(true); }),
                intakeAlong(follower, mechanisms, sequential(
                        approach(follower, clock, atPickupSpeed(path7()), flower, false),
                        flowerShuffle(follower, clock))));
        long[] routeStart = {0};
        return sequential(
                parallel(instant(() -> routeStart[0] = clock.getAsLong()), // START time for PARK_LEAVE_BY_S
                        stoppedShot(follower, clock, mechanisms, BioBuzzAutoConfig.PRELOAD_BALL_COUNT, SHORT_FEED_S, 0, 0,
                                Double.NaN)), // Preload: distance-table RPM.
                intakeAlong(follower, mechanisms, wallPickup),
                // Keep intaking through the 0.7 s stop: the last wall ball is still being pulled
                // in when the chassis stops against the wall.
                parallel(pauseDrive(follower, clock, WALL_PAUSE_NS), mechanisms.command(
                        BioBuzzAutoMechanisms.Action.intakeFor(WALL_PAUSE_NS / 1e9,
                                BioBuzzAutoConfig.COLLECTION_TIMEOUT_S), clock, AutoPath::mechanismFailure)),
                toSecondShot,
                toWallShot(follower, clock, wallShot), // Forward into the wall for volley 2.
                volley2,
                backToSecondShot(follower), // Back to the end of path 5.
                // FLOWER pickup; cut short if only the smallest volley 3 still fits.
                endBy(follower, mechanisms, flowerPickup, clock, routeStart, VOLLEY3_START_BY_S),
                volley3(follower, clock, mechanisms, routeStart), // Stopped volley right at the FLOWER.
                park(follower, clock)); // Path 14.
    }

    /** From the end of path 5 straight into the wall at pickup speed; ends when the wall stops the robot. */
    private static Command toWallShot(Follower follower, LongSupplier clock, Approach wallShot) {
        return lazy(() -> approach(follower, clock, atPickupSpeed(toWallPath(follower.pose())), wallShot, true));
    }

    /** From the wall back to the end of path 5, at route speed. */
    private static Command backToSecondShot(Follower follower) {
        return lazy(() -> follow(follower, atRouteSpeed(fromWallPath(follower.pose()))));
    }

    /**
     * Volley 3, sized at its start to end by PARK_LEAVE_BY_S (an interrupted shot would count as a
     * mechanism failure and abort the route before the park). Skipped when even the shortest feed
     * no longer fits.
     */
    private static Command volley3(Follower follower, LongSupplier clock, BioBuzzAutoMechanisms mechanisms,
                                   long[] routeStart) {
        return lazy(() -> {
            double left = PARK_LEAVE_BY_S - (clock.getAsLong() - routeStart[0]) / 1e9;
            double[] plan = volley3Plan(left);
            if (plan == null) return pauseDrive(follower, clock, 0); // No time left: go park.
            Command shoot = mechanisms.command(BioBuzzAutoMechanisms.Action.shootFor(
                    BioBuzzAutoConfig.STAGED_BALL_COUNT, plan[0], plan[1], VOLLEY3_RPM), clock, AutoPath::mechanismFailure);
            return parallel(pauseDrive(follower, clock, 0), shoot);
        });
    }

    /**
     * {feed seconds, spin-up timeout seconds} for volley 3 with {@code secondsLeft} before the park, or null.
     * The timeout covers getting ready AND the gate opening (it runs until feeding starts).
     */
    static double[] volley3Plan(double secondsLeft) {
        if (!Double.isFinite(secondsLeft)) return null;
        double feed = Math.min(SHORT_FEED_S,
                secondsLeft - VOLLEY3_END_MARGIN_S - VOLLEY3_GATE_S - VOLLEY3_MIN_SPINUP_S);
        if (feed < VOLLEY3_MIN_FEED_S - 1e-9) return null;
        double spinup = Math.min(BioBuzzAutoConfig.SHOOT_SPINUP_TIMEOUT_S, secondsLeft - feed - VOLLEY3_END_MARGIN_S);
        return new double[]{feed, spinup};
    }

    /** Slight side-to-side, then back-and-forth moves from wherever path 7 stopped at the FLOWER. */
    private static Command flowerShuffle(Follower follower, LongSupplier clock) {
        long[] started = {0}, lastMove = {0};
        Pose[] anchor = {null};
        return Command.build().setStart(() -> {
            Pose from = follower.pose();
            follower.follow(atPickupSpeed(flowerShufflePath(from)));
            started[0] = lastMove[0] = clock.getAsLong();
            anchor[0] = from;
        }).setDone(() -> {
            long now = clock.getAsLong();
            Pose pose = follower.pose();
            if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) {
                throw new IllegalStateException("Invalid Pinpoint pose during the FLOWER shuffle");
            }
            if (pose.distance(anchor[0]) >= APPROACH_PROGRESS_IN) { anchor[0] = pose; lastMove[0] = now; }
            boolean done = follower.atParametricEnd() || now - lastMove[0] >= FLOWER_SHUFFLE_STALL_NS
                    || now - started[0] >= FLOWER_SHUFFLE_MAX_NS;
            if (done) stopDrive(follower);
            return done;
        });
    }

    /** The five FLOWER_SHUFFLE_STEPS_IN waypoints from {@code from} (robot-relative), holding its heading. */
    static Path flowerShufflePath(Pose from) {
        double h = from.heading();
        double fx = Math.cos(h), fy = Math.sin(h); // forward: into the FLOWER
        double rx = fy, ry = -fx;                  // robot right
        Pose[] points = new Pose[FLOWER_SHUFFLE_STEPS_IN.length + 1];
        points[0] = from;
        for (int i = 0; i < FLOWER_SHUFFLE_STEPS_IN.length; i++) {
            double right = FLOWER_SHUFFLE_STEPS_IN[i][0], forward = FLOWER_SHUFFLE_STEPS_IN[i][1];
            points[i + 1] = shifted(from, rx * right + fx * forward, ry * right + fy * forward);
        }
        return path(line(points[0], points[1]).constant(from), line(points[1], points[2]).constant(from),
                line(points[2], points[3]).constant(from), line(points[3], points[4]).constant(from),
                line(points[4], points[5]).constant(from));
    }

    private static Pose shifted(Pose pose, double dx, double dy) {
        return POSES.of(pose.x() + dx, pose.y() + dy, Math.toDegrees(pose.heading()));
    }

    /** Path 14 from wherever the robot is, at route speed, then hold still until the auto ends. */
    private static Command park(Follower follower, LongSupplier clock) {
        return sequential(lazy(() -> follow(follower, atRouteSpeed(path14(follower.pose())))),
                pauseDrive(follower, clock, Long.MAX_VALUE));
    }

    /** Runs {@code inner} but cuts it short once {@code leaveByS} seconds have passed since START. */
    private static Command endBy(Follower follower, BioBuzzAutoMechanisms mechanisms, Command inner,
                                 LongSupplier clock, long[] routeStart, double leaveByS) {
        boolean[] active = {false};
        long leaveByNs = Math.round(leaveByS * 1e9);
        return Command.build().requiring(follower, mechanisms)
                .setStart(() -> { active[0] = true; inner.start(); })
                .setExecute(inner::execute)
                .setDone(() -> inner.done() || clock.getAsLong() - routeStart[0] >= leaveByNs)
                .setEnd(reason -> {
                    if (!active[0]) return;
                    active[0] = false;
                    inner.end(reason);
                });
    }

    /**
     * Stopped volley: the drive stays stopped for at least {@code minimumStopNs} and for
     * {@code holdAfterNs} after the feed window ends, whichever is later.
     */
    private static Command stoppedShot(Follower follower, LongSupplier clock, BioBuzzAutoMechanisms mechanisms,
                                       int count, double feedSeconds, long minimumStopNs, long holdAfterNs, double rpm) {
        double timeout = BioBuzzAutoConfig.SHOOT_SPINUP_TIMEOUT_S;
        Command shoot = mechanisms.command(Double.isNaN(rpm)
                        ? BioBuzzAutoMechanisms.Action.shootFor(count, feedSeconds, timeout)
                        : BioBuzzAutoMechanisms.Action.shootFor(count, feedSeconds, timeout, rpm),
                clock, AutoPath::mechanismFailure);
        if (holdAfterNs > 0) shoot = sequential(shoot, pauseDrive(follower, clock, holdAfterNs));
        return parallel(pauseDrive(follower, clock, minimumStopNs), shoot);
    }

    private static Command intakeAlong(Follower follower, BioBuzzAutoMechanisms mechanisms, Command movement) {
        boolean[] active = {false};
        return Command.build().requiring(follower, mechanisms)
                .setStart(() -> { active[0] = true; mechanisms.manualIntake(true); movement.start(); })
                .setExecute(movement::execute).setDone(movement::done)
                .setEnd(reason -> {
                    if (!active[0]) return; // Ivy may end children that have not started.
                    active[0] = false;
                    try { movement.end(reason); }
                    finally { mechanisms.manualIntake(false); }
                });
    }

    private static void mechanismFailure(String reason) {
        // Abort the composition immediately; never let a failed volley start the next path.
        throw new IllegalStateException(reason);
    }

    static void stopAll(Follower follower, BioBuzzAutoMechanisms mechanisms, Command route) {
        stopAll(follower, mechanisms, route, null);
    }

    static void stopAll(Follower follower, BioBuzzAutoMechanisms mechanisms, Command route, FlowerLever flower) {
        // Mark mechanisms closed before Ivy runs interruption callbacks. A normal STOP or
        // cleanup after a sensor/aim failure is not a second failed shooting command.
        try { mechanisms.stop(); }
        finally {
            try { if (route != null) Scheduler.cancel(route); }
            finally {
                Scheduler.reset();
                try { if (flower != null) flower.stop(); }
                finally { stopDrive(follower); }
            }
        }
    }

    private static Path atRouteSpeed(Path path) {
        return path.with(Constants.foresightConfig.maxPathSpeed.at(SPEED_FRACTION));
    }

    private static Path atPickupSpeed(Path path) {
        return path.with(Constants.foresightConfig.maxPathSpeed.at(BioBuzzAutoConfig.PICKUP_SPEED_FRACTION),
                Constants.foresightConfig.maxVelocityConstraint.at(BioBuzzAutoConfig.PICKUP_MAX_VELOCITY_IN_S));
    }

    private static Command pauseDrive(Follower follower, LongSupplier clock, long durationNs) {
        long[] started = {0};
        return Command.build().setStart(() -> {
            stopDrive(follower);
            started[0] = clock.getAsLong();
        }).setDone(() -> clock.getAsLong() - started[0] >= durationNs);
    }

    private static void stopDrive(Follower follower) {
        try {
            follower.stop();
        } finally {
            follower.drivetrain.stop();
        }
    }

    /**
     * Follows a segment that drives into balls. It finishes on Pedro's end signal (when allowed),
     * within the arrival radius, or after the stall window passes with less than 0.25 in of new
     * progress, so balls or a field element blocking the robot can never hang the route.
     */
    private static Command approach(Follower follower, LongSupplier clock, Path path, Approach watch,
                                    boolean pedroEndCounts) {
        return Command.build().setStart(() -> {
            follower.follow(path);
            watch.start(follower.pose(), clock.getAsLong());
        }).setDone(() -> (pedroEndCounts && (follower.atParametricEnd() || follower.holding()))
                || watch.finished(follower, clock.getAsLong()));
    }


    private static final class Approach {
        private final Pose target;
        private final double arrivalIn;
        private final long stallNs;
        private double closestDistance;
        private long lastProgress;

        Approach(Pose target, double arrivalIn, long stallNs) {
            this.target = target; this.arrivalIn = arrivalIn; this.stallNs = stallNs;
        }

        void start(Pose pose, long now) {
            closestDistance = pose.distance(target);
            lastProgress = now;
        }

        boolean finished(Follower follower, long now) {
            Pose pose = follower.pose();
            double distance = pose.distance(target);
            if (!Double.isFinite(distance) || !Double.isFinite(pose.heading())) {
                throw new IllegalStateException("Invalid Pinpoint pose approaching " + target);
            }
            if (distance <= arrivalIn) return true;
            if (closestDistance - distance >= APPROACH_PROGRESS_IN) {
                closestDistance = distance;
                lastProgress = now;
            }
            if (now - lastProgress < stallNs) return false;

            // Stop pushing: the pickup and the final volley happen right here.
            stopDrive(follower);
            return true;
        }
    }

    static Path path1() {
        return curve(START, POSES.of(37.8335, 44.6525, 0), POINT_1).linear(START, POINT_1);
    }

    static Path path2() {
        return line(POINT_1, POINT_2).tangent();
    }

    static Path path3() {
        return line(POINT_2, POINT_3).reverseTangent();
    }

    static Path path4() {
        return line(POINT_3, POINT_4).constant(POINT_4);
    }

    static Path path5() {
        return curve(POINT_4, POSES.of(16.3139, 96.4996, 0), POINT_5).linear(POINT_4, POINT_5);
    }

    static Path path6() {
        return line(POINT_5, POINT_6).constant(POINT_6);
    }

    static Path path7() {
        return line(POINT_6, POINT_7).constant(POINT_7);
    }

    /** Volley 2 approach: from the end of path 5 straight forward into the wall, heading held at 90 deg. */
    static Path toWallPath() {
        return toWallPath(POINT_5);
    }

    static Path toWallPath(Pose from) {
        return line(from, WALL_SHOT_TARGET).constant(POINT_5);
    }

    /** After volley 2: from wherever the wall stopped the robot back to the end of path 5. */
    static Path fromWallPath(Pose from) {
        return line(from, POINT_5).constant(POINT_5);
    }

    static Path path14() {
        return path14(SHUFFLE_END);
    }

    /**
     * Park curve from where the robot is. The route file starts its heading at 0 deg, but the robot
     * faces ~90 deg at the FLOWER, so the heading goes from the actual heading to 90 deg instead of
     * spinning a quarter turn while parking.
     */
    static Path path14(Pose from) {
        return curve(from, PATH14_CONTROL, POINT_14).linear(from, POINT_14);
    }
}
