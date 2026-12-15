package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import java.util.Collections;
import java.util.Map;

/** Checks the direct visualizer route against its exported geometry and heading modes. */
public final class AutoPathRegression {
    public static void main(String[] args) {
        assertRegistered(AutoPath.class, "AutoPath");
        assertRegistered(AutoPathDriveOnly.class, "AutoPath (Drive Only)");
        assertRegistered(AutoPathFeedWait.class, "AutoPath Feed Wait");
        assertRegistered(ParkAuto.class, "Park Auto (far corner)");
        if (new AutoPath().feedWaitForFlywheel() || !new AutoPathFeedWait().feedWaitForFlywheel()
                || new AutoPathDriveOnly().feedWaitForFlywheel()) {
            throw new AssertionError("Only AutoPath Feed Wait pauses the feed for the flywheel");
        }
        if (org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL) {
            throw new AssertionError("The feed wait stays off by default");
        }
        assertRegistered(org.firstinspires.ftc.teamcode.autonomous.BioBuzzAuto.class, "BioBuzz Pedro Auto");
        assertRegistered(BioBuzzAuto.class, "BioBuzz Auto"); // Replaced by the teammate's Pedro route.
        Path[] paths = {AutoPath.path1(), AutoPath.path2(), AutoPath.path3(), AutoPath.path4(),
                AutoPath.path5(), AutoPath.path6(), AutoPath.path7()};
        double[][] xy = {{54.6728, 423.17683 / 25.4 / 2}, {7.4387, 15.6441}, {7.346, 3.0739}, {7.2845, 15.5174},
                {26.4473, 15.5231}, {59.3283, 124.8302}, {46.3331, 112.0792},
                {46.4542, 139.1063}};
        for (int i = 0; i < paths.length; i++) {
            assertPoint(paths[i].get(0), xy[i][0], xy[i][1]);
            assertPoint(paths[i].get(1), xy[i + 1][0], xy[i + 1][1]);
        }
        // Team route 2026-12-06: path 5's end -> straight forward into the wall (volley 2) -> back; volley 3 at
        // the FLOWER (no path 13); path 14 parks from the FLOWER.
        double wallY = 144.0 - 423.17683 / 25.4 / 2 + 1.0;
        Path toWall = AutoPath.toWallPath(), fromWall = AutoPath.fromWallPath(PoseFactory.degrees().of(59.3283, 133.2, 90));
        assertPoint(toWall.get(0), 59.3283, 124.8302);
        assertPoint(toWall.get(1), 59.3283, wallY);
        assertHeading(toWall.heading(.5), Math.PI / 2);
        assertPoint(fromWall.get(0), 59.3283, 133.2);
        assertPoint(fromWall.get(1), 59.3283, 124.8302);
        assertHeading(fromWall.heading(.5), Math.PI / 2);
        if (AutoPath.VOLLEY2_RPM != 3100.0 || AutoPath.VOLLEY3_RPM != 3090.0) {
            throw new AssertionError("Volley 2 shoots at 3100 RPM and volley 3 at 3090 RPM (team 2026-12-06)");
        }
        Path p14 = AutoPath.path14();
        assertPoint(p14.get(0), 47.0358, 138.5585);
        assertPoint(p14.get(1), 9.91, 114.85);
        assertPoint(p14.get(.5), (47.0358 + 2 * 47.1078 + 9.91) / 4, (138.5585 + 2 * 90.981 + 114.85) / 4);
        assertHeading(p14.heading(0), Math.PI / 2);
        assertHeading(p14.heading(1), Math.PI / 2);
        // Park Auto (team 2026-12-06): far corner on the parking-zone side -> AutoPath's park spot, facing the far wall.
        Path park = ParkAuto.parkPath();
        assertPoint(park.get(0), 448.7 / 25.4 / 2, 141.0 - 423.17683 / 25.4 / 2);
        assertPoint(park.get(1), 9.91, 114.85);
        assertPoint(park.get(.5), (448.7 / 25.4 / 2 + 9.91) / 2, (141.0 - 423.17683 / 25.4 / 2 + 114.85) / 2);
        for (double t : new double[]{0, .5, 1}) assertHeading(park.heading(t), Math.PI / 2);
        double[] corner = FieldGeometry.parkCornerPose();
        if (Math.abs(ParkAuto.START.x() - corner[0]) > 1e-9 || Math.abs(ParkAuto.START.y() - corner[1]) > 1e-9
                || Math.abs(ParkAuto.START.heading() - corner[2]) > 1e-9 || ParkAuto.PARK != AutoPath.POINT_14) {
            throw new AssertionError("Park Auto starts at the re-localize corner and ends on AutoPath's park spot");
        }
        Integer carried = Robot.carriedTurretReferenceTicks;
        Robot.carriedTurretReferenceTicks = 123;
        ParkAuto.carryTurretZero(null);
        if (Robot.carriedTurretReferenceTicks != 123) throw new AssertionError("No turret motor leaves the carried zero alone");
        Robot.carriedTurretReferenceTicks = carried;
        checkVolley3Plan();
        if (!org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.SHOOTER_VOLTAGE_COMPENSATION
                || org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.SHOOT_READY_RPM_TOLERANCE != 65.0) {
            throw new AssertionError("Auto: voltage-scaled F on, ready window +/-65 RPM (1.5 encoder steps)");
        }
        assertHeading(paths[0].heading(.5), Math.toRadians(270));
        assertHeading(paths[1].heading(.5), Math.atan2(3.0739 - 15.6441, 7.346 - 7.4387));
        assertHeading(paths[2].heading(.5), Math.atan2(15.5174 - 3.0739, 7.2845 - 7.346) + Math.PI);
        assertHeading(paths[3].heading(.5), -Math.PI / 2);
        assertHeading(paths[4].heading(0), -Math.PI / 2);
        assertHeading(paths[4].heading(1), Math.PI / 2);
        for (int i = 5; i < paths.length; i++) assertHeading(paths[i].heading(.5), Math.PI / 2);
        assertPoint(paths[0].get(.5), (54.6728 + 2 * 37.8335 + 7.4387) / 4, (423.17683 / 25.4 / 2 + 2 * 44.6525 + 15.6441) / 4);
        assertPoint(paths[4].get(.5), (26.4473 + 2 * 16.3139 + 59.3283) / 4,
                (15.5231 + 2 * 96.4996 + 124.8302) / 4);
        checkFlowerExit(false);
        checkFlowerExit(true);
        checkAutoTurretSearch();
        System.out.println("Passed eight-path geometry (park), Park Auto, FLOWER shuffle, headings, speed, pauses, FLOWER recovery, and registration checks.");
    }

    /** AutoPath's turret sweeps whenever the tag is lost, even though the heading is known. */
    private static void checkAutoTurretSearch() {
        double[] now = {0};
        Robot.TurretAimController aim = new Robot.TurretAimController(
                Robot.TURRET_MIN_DEG, Robot.TURRET_MAX_DEG, () -> now[0], new Robot.TurretGains());
        double held = aim.update(0, false, Double.NaN, 0, true, 90, 0, 0, 0);
        if (held != 0) throw new AssertionError("Default (TeleOp) turret holds its start direction, no sweep");
        Robot.TurretAimController auto = new Robot.TurretAimController(
                Robot.TURRET_MIN_DEG, Robot.TURRET_MAX_DEG, () -> now[0], new Robot.TurretGains());
        auto.searchWhenTagLost = true;
        if (Math.abs(auto.update(0, false, Double.NaN, 0, true, 90, 0, 0, 0)) < Robot.TURRET_SEARCH_POWER - 1e-9) {
            throw new AssertionError("Autonomous turret must sweep for the HIVE before the first tag");
        }
        now[0] = 100;
        if (auto.update(20, true, 10, 1, true, 90, 0, 0, 0) <= 0) {
            throw new AssertionError("A seen tag to the right must be tracked");
        }
        now[0] = 300; // Brief dropout: keep reacquiring the last tag.
        if (auto.update(25, false, Double.NaN, 1, true, 90, 0, 0, 0) <= 0) {
            throw new AssertionError("A brief tag dropout keeps tracking toward the last tag");
        }
        now[0] = 5000; // Tag gone (e.g. robot drove to the 2nd shooting spot): sweep to find it again.
        double after = auto.update(30, false, Double.NaN, 1, true, 90, 0, 0, 0);
        if (Math.abs(Math.abs(after) - Robot.TURRET_SEARCH_POWER) > 1e-9) {
            throw new AssertionError("Once the tag is lost, AutoPath's turret sweeps instead of holding a stale bearing");
        }
    }

    private static void checkVolley3Plan() {
        double[] full = AutoPath.volley3Plan(10);
        if (full == null || full[0] != AutoPath.SHORT_FEED_S
                || full[1] != org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.SHOOT_SPINUP_TIMEOUT_S) {
            throw new AssertionError("Plenty of time: volley 3 gets the full 1.6 s feed and normal spin-up timeout");
        }
        double[] tight = AutoPath.volley3Plan(2.0);
        double ready = AutoPath.VOLLEY3_MIN_SPINUP_S + AutoPath.VOLLEY3_GATE_S; // get ready + open the gate
        if (tight == null || Math.abs(tight[0] - (2.0 - AutoPath.VOLLEY3_END_MARGIN_S - ready)) > 1e-9
                || Math.abs(tight[0] + tight[1] + AutoPath.VOLLEY3_END_MARGIN_S - 2.0) > 1e-9) {
            throw new AssertionError("Short on time: volley 3's feed shrinks so it still ends before the park");
        }
        // Run logs 2026-12-05/06: with 2.06 s / 2.68 s left, ready after 0.42 s / 0.34 s and the gate open
        // ~0.27 s later. The timeout (until feeding starts) must cover both, or the volley is skipped.
        for (double[] run : new double[][]{{2.06, 0.42}, {2.68, 0.34}}) {
            double[] plan = AutoPath.volley3Plan(run[0]);
            if (plan == null || plan[1] < run[1] + 0.27 + 0.1) {
                throw new AssertionError("Volley 3's spin-up timeout covers getting ready plus the gate opening");
            }
        }
        if (AutoPath.VOLLEY3_GATE_S < org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.GATE_OPEN_WAIT_SECONDS
                || AutoPath.VOLLEY3_GATE_S < org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.GATE_RELIEF_SECONDS) {
            throw new AssertionError("Volley 3's gate allowance covers the gate-open wait and the reversal");
        }
        double minimum = AutoPath.VOLLEY3_MIN_FEED_S + ready + AutoPath.VOLLEY3_END_MARGIN_S;
        if (AutoPath.volley3Plan(minimum - 0.01) != null || AutoPath.volley3Plan(minimum + 0.01) == null) {
            throw new AssertionError("Volley 3 is skipped only when even the shortest feed no longer fits");
        }
        if (Math.abs(AutoPath.VOLLEY3_START_BY_S - (AutoPath.PARK_LEAVE_BY_S - minimum)) > 1e-9) {
            throw new AssertionError("The FLOWER pickup is cut when only the smallest volley 3 still fits");
        }
        if (AutoPath.VOLLEY2_FEED_S != AutoPath.SHORT_FEED_S) throw new AssertionError("Volley 2 feeds 1.6 s like volleys 1 and 3");
    }

    private static void checkFlowerExit(boolean stalled) {
        PoseFactory poses = PoseFactory.degrees();
        Navigation navigation = new Navigation();
        Drive drive = new Drive();
        Tracking follower = new Tracking(navigation, drive);
        long[] now = {0};
        double originalSpeed = Constants.foresightConfig.maxPathSpeed.get();
        Command route = AutoPath.route(follower, () -> now[0]);
        Scheduler.reset();
        try {
            Scheduler.schedule(route);
            assertStep(follower, 1);
            now[0] += 2_000_000_000L;
            tickRoute();
            assertStep(follower, 1);
            arrive(follower, navigation);
            assertStep(follower, 2);
            // No early cutoff: 2.5 in short of point 2 the robot keeps driving.
            navigation.setPose(poses.of(8.0348, 2.4997, -90.9351));
            follower.atEnd = false;
            tickRoute();
            if (follower.idle() || follower.pathsStarted != 2) {
                throw new AssertionError("Path 2 must drive all the way to point 2, not stop 3 in early");
            }
            if (stalled) {
                // Safety: balls block the robot short of point 2 and it stops making progress.
                navigation.setPose(poses.of(8.1313, 8.41, -90.9351));
                follower.atEnd = false;
                tickRoute();
                now[0] += AutoPath.WALL_STALL_NS - 1_000_000L;
                tickRoute();
                if (follower.idle()) throw new AssertionError("Keep pressing into the wall until the stall window ends");
                now[0] += 1_000_000L;
            } else {
                navigation.setPose(follower.currentPath().endPose());
                follower.atEnd = true;
            }
            int stopsBeforePause = drive.stops;
            if (AutoPath.WALL_STALL_NS != 350_000_000L || AutoPath.WALL_PAUSE_NS != 350_000_000L
                    || AutoPath.SPEED_FRACTION != 1.0) {
                throw new AssertionError("Wall stall and pause are 0.35 s (halved 2026-11-29); route speed is 100%");
            }
            tickRoute();
            if (!follower.idle() || drive.stops <= stopsBeforePause || follower.pathsStarted != 2) {
                throw new AssertionError("No wall shuffle: path 2's end goes straight to the stopped wall pause");
            }
            now[0] += AutoPath.WALL_PAUSE_NS - 1_000_000L;
            tickRoute();
            if (follower.pathsStarted != 2) throw new AssertionError("Path 3 must wait the full wall pause");
            now[0] += 1_000_000L;
            tickRoute();

            for (int step = 3; step <= 5; step++) {
                assertStep(follower, step);
                arrive(follower, navigation);
            }
            if (AutoPath.FLOWER_STALL_NS != 1_000_000_000L || AutoPath.PARK_LEAVE_BY_S != 26.7) {
                throw new AssertionError("FLOWER stall 1 s; park (path 14) leaves by 26.7 s");
            }
            // Volley 2 at the wall (team route 2026-12-06): straight forward from path 5's end at pickup speed.
            tickRoute();
            double pickup = org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.PICKUP_SPEED_FRACTION;
            if (follower.pathsStarted != 6 || follower.idle() || Constants.foresightConfig.maxPathSpeed.get() != pickup) {
                throw new AssertionError("After path 5 the robot drives into the wall at pickup speed");
            }
            assertPoint(follower.currentPath().get(0), 59.3283, 124.8302);
            assertPoint(follower.currentPath().get(1), 59.3283, 144.0 - 423.17683 / 25.4 / 2 + 1.0);
            // The wall stops it short of the target: it ends by stalling.
            navigation.setPose(poses.of(59.3283, 133.2, 90));
            follower.atEnd = false;
            tickRoute();
            now[0] += AutoPath.WALL_STALL_NS - 1_000_000L;
            tickRoute();
            if (follower.idle()) throw new AssertionError("Keep pressing into the wall until its stall window ends");
            now[0] += 1_000_000L;
            tickRoute();
            if (!follower.idle() || follower.pathsStarted != 6) throw new AssertionError("Stopped at the wall for volley 2");
            if (AutoPath.SECOND_SHOT_PAUSE_NS != 2_600_000_000L) throw new AssertionError("Drive-only volley 2 stand-in is 2.6 s");
            now[0] += 2_599_000_000L;
            tickRoute();
            if (follower.pathsStarted != 6) throw new AssertionError("Drive-only waits 2.6 s at the wall for volley 2");
            now[0] += 1_000_000L;
            tickRoute();
            // Back from the wall to the end of path 5 at route speed, then path 6.
            if (follower.pathsStarted != 7 || Constants.foresightConfig.maxPathSpeed.get() != AutoPath.SPEED_FRACTION) {
                throw new AssertionError("After volley 2 the robot drives back from the wall at route speed");
            }
            assertPoint(follower.currentPath().get(0), 59.3283, 133.2);
            assertPoint(follower.currentPath().get(1), 59.3283, 124.8302);
            arrive(follower, navigation);
            assertStep(follower, 6);
            arrive(follower, navigation);
            assertStep(follower, 7);

            if (stalled) {
                navigation.setPose(poses.of(42.10, 130.0, 90));
                follower.atEnd = true; // Path projection alone cannot establish arrival at FLOWER.
                tickRoute();
                now[0] += AutoPath.FLOWER_STALL_NS - 100_000_000L;
                tickRoute();
                assertStep(follower, 7);
                navigation.setPose(poses.of(42.10, 131.0, 90));
                tickRoute();
                now[0] += AutoPath.FLOWER_STALL_NS - 1_000_000L;
                tickRoute();
                assertStep(follower, 7);
                int stopsBeforeEscape = drive.stops;
                now[0] += 1_000_000L;
                tickRoute();
                if (drive.stops <= stopsBeforeEscape) throw new AssertionError("Stall must stop pushing");
            } else {
                arrive(follower, navigation);
            }
            Pose atFlower = navigation.state().pose();
            tickRoute();
            // FLOWER shuffle: one short pickup-speed follow from where path 7 stopped.
            double pickupSpeed = org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.PICKUP_SPEED_FRACTION;
            if (follower.pathsStarted != 10 || follower.idle() || Constants.foresightConfig.maxPathSpeed.get() != pickupSpeed) {
                throw new AssertionError("The FLOWER shuffle starts at pickup speed right after path 7");
            }
            Path shuffle = follower.currentPath();
            assertPoint(shuffle.get(0), atFlower.x(), atFlower.y());
            double h = atFlower.heading();
            // Team-tweaked shuffle (2026-11-29): five robot-relative {right, forward} waypoints from the stop.
            double[][] steps = AutoPath.FLOWER_SHUFFLE_STEPS_IN;
            double rx = Math.sin(h), ry = -Math.cos(h), fx = Math.cos(h), fy = Math.sin(h);
            double[] last = steps[steps.length - 1];
            assertPoint(shuffle.endPose(), atFlower.x() + rx * last[0] + fx * last[1],
                    atFlower.y() + ry * last[0] + fy * last[1]);
            assertHeading(shuffle.heading(.5), h);
            for (int i = 0; i < steps.length; i++) {
                // The shuffle passes through every waypoint (sampled; segments are split by length).
                double wx = atFlower.x() + rx * steps[i][0] + fx * steps[i][1];
                double wy = atFlower.y() + ry * steps[i][0] + fy * steps[i][1];
                double closest = Double.POSITIVE_INFINITY;
                for (int k = 0; k <= 2000; k++) {
                    Pose q = shuffle.get(k / 2000.0);
                    closest = Math.min(closest, Math.hypot(q.x() - wx, q.y() - wy));
                }
                if (closest > 0.02) throw new AssertionError("The FLOWER shuffle misses waypoint " + i + " by " + closest + " in");
            }
            double firstRight = rx * (shuffle.get(0.1).x() - atFlower.x()) + ry * (shuffle.get(0.1).y() - atFlower.y());
            if (firstRight <= 0) throw new AssertionError("The FLOWER shuffle moves RIGHT first");
            double farthest = 0;
            for (int i = 0; i <= 400; i++) {
                Pose q = shuffle.get(i / 400.0);
                farthest = Math.max(farthest, Math.hypot(q.x() - atFlower.x(), q.y() - atFlower.y()));
            }
            if (farthest > 2.5) throw new AssertionError("The FLOWER shuffle stays within 2.5 in of the stop: " + farthest);
            // Pressed into the FLOWER: no movement, so the shuffle ends after its stall window.
            now[0] += AutoPath.FLOWER_SHUFFLE_STALL_NS - 1_000_000L;
            tickRoute();
            if (follower.pathsStarted != 10 || follower.idle()) throw new AssertionError("Keep shuffling until the stall window ends");
            now[0] += 1_000_000L;
            tickRoute();
            // Volley 3 stand-in right at the FLOWER (no path 13 since 2026-12-06), then path 14 parks.
            if (!follower.idle() || follower.pathsStarted != 10) throw new AssertionError("Drive-only stops at the FLOWER for the volley 3 stand-in");
            now[0] += 1_999_000_000L;
            tickRoute();
            if (follower.pathsStarted != 10) throw new AssertionError("Drive-only waits 2 s at the FLOWER");
            now[0] += 1_000_000L;
            tickRoute();
            tickRoute();
            if (follower.pathsStarted != 11) throw new AssertionError("Then path 14 parks from the FLOWER");
            assertPoint(follower.currentPath().get(0), atFlower.x(), atFlower.y());
            assertPoint(follower.currentPath().get(1), 9.91, 114.85);
            assertHeading(follower.currentPath().heading(1), Math.PI / 2);
            arrive(follower, navigation);
            if (!follower.idle() || !Scheduler.isScheduled(route)) {
                throw new AssertionError("Drive-only parks with path 14, then holds still");
            }
        } finally {
            Scheduler.cancel(route);
            follower.stop();
            Scheduler.reset();
        }
        if (Constants.foresightConfig.maxPathSpeed.get() != originalSpeed) {
            throw new AssertionError("AutoPath speed must stay scoped to its paths");
        }
    }

    private static void arrive(Tracking follower, Navigation navigation) {
        navigation.setPose(follower.currentPath().endPose());
        follower.atEnd = true;
        tickRoute();
    }

    private static void tickRoute() {
        // A child group can finish one iteration before its parent advances.
        for (int i = 0; i < 3; i++) Scheduler.execute();
    }

    /** step = route path number 1-8 (one follow per path, plus the FLOWER shuffle between 7 and 8). */
    private static void assertStep(Tracking follower, int step) {
        // Only path 2 (into the wall balls) and path 7 (FLOWER intake) run slower than the route speed.
        double expected = step == 2 || step == 7
                ? org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig.PICKUP_SPEED_FRACTION : AutoPath.SPEED_FRACTION;
        int started = step >= 6 ? step + 2 : step; // Into the wall and back (volley 2) are two follows before path 6.
        if (follower.pathsStarted != started || Constants.foresightConfig.maxPathSpeed.get() != expected) {
            throw new AssertionError("Expected path " + step + " at " + expected + " speed, saw path "
                    + follower.pathsStarted + " at " + Constants.foresightConfig.maxPathSpeed.get());
        }
    }

    static final class Navigation implements Localizer {
        private Pose pose = AutoPath.path1().get(0);

        @Override public MotionState state() { return MotionState.ofVelocity(pose, Velocity.zero()); }
        @Override public void setPose(Pose pose) { this.pose = pose; }
        @Override public void update() { }
        @Override public void reset() { }
    }

    static final class Drive implements Drivetrain {
        int stops;

        @Override public void drive(DrivePowers powers, boolean manual) { }
        @Override public void stop() { stops++; }
        @Override public void stop(boolean brake) { stop(); }
        @Override public double maxScaling(DrivePowers a, DrivePowers b) { return 1; }
        @Override public double interpolateVelocity(double x, double y, double turn) { return 1; }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
    }

    static final class Tracking extends Follower {
        int pathsStarted;
        boolean atEnd;

        Tracking(Navigation navigation, Drive drive) {
            super(navigation, drive, new Foresight(Constants.foresightConfig));
        }

        @Override public boolean atParametricEnd() { return atEnd; }

        @Override
        public void follow(Path path) {
            super.follow(path);
            pathsStarted++;
            atEnd = false;
        }
    }

    private static void assertRegistered(Class<?> type, String name) {
        Autonomous opMode = type.getAnnotation(Autonomous.class);
        if (type.isAnnotationPresent(Disabled.class) || opMode == null || !opMode.name().equals(name)) {
            throw new AssertionError("Expected Driver Station entry " + name);
        }
    }

    private static void assertPoint(Pose pose, double x, double y) {
        if (Math.hypot(pose.x() - x, pose.y() - y) > 1e-6) {
            throw new AssertionError("Unexpected route endpoint " + pose);
        }
    }

    private static void assertHeading(double actual, double expected) {
        double delta = actual - expected;
        if (Math.abs(Math.atan2(Math.sin(delta), Math.cos(delta))) > 1e-6) {
            throw new AssertionError("Unexpected route heading " + Math.toDegrees(actual));
        }
    }
}
