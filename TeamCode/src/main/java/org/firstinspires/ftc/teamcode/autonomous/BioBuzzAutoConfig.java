package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.Robot;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/** Review gates and initial test policy. None of these approvals is inferred from an export. */
public final class BioBuzzAutoConfig {
    // The team confirmed drivetrain, localization and mechanisms have already been tested.
    // These are not additional approval gates; runtime hardware/sensor checks remain active.
    // Point 4 was clarified to be the intake tip, not the chassis center.
    public static final double ROBOT_LENGTH_IN = 423.17683 / 25.4; // Measured 2026-11-23 (was 427.284 mm).
    public static final double ROBOT_WIDTH_IN = 448.7 / 25.4;
    public static double INTAKE_TIP_FORWARD_IN = 213.642 / 25.4; // Team measurement in millimeters, converted to inches.
    public static double INTAKE_TIP_LEFT_IN = 0.0; // Centered intake assumption; adjust if offset left/right.

    public static final int PRELOAD_BALL_COUNT = 4;
    public static final int STAGED_BALL_COUNT = 4;
    public static final int FLOWER_BALL_COUNT = 4;
    public static final double COLLECTION_TIMEOUT_S = 10.0;
    // Initial test window, not a measured time to acquire four balls. Tune on the robot.
    public static final double FLOWER_INTAKE_SECONDS = 2.0;
    public static final double SHOOT_TIMEOUT_S = 7.0;
    // Hard backstop for one timed volley to start feeding. AutoPath skips the volley and keeps
    // driving if it is ever reached (broken flywheel/gate); it no longer ends the whole run.
    public static final double SHOOT_SPINUP_TIMEOUT_S = 6.0;
    // Continuous feed window AFTER the gate has finished opening; tune from robot trials.
    public static final double SHOOT_BURST_SECONDS = 2.0;
    // Auto needs 0.30 s in a row inside the band. The encoder reads in 42.9 RPM steps, so with +/-50 a
    // flywheel ~20 RPM low flickered between "in" (3043 of 3056) and "out" (3000) and never qualified:
    // volley 2 of the 2026-12-05 run waited for the 3.5 s force-feed with the flywheel at speed.
    // +/-65 (1.5 reading steps) since 2026-12-05.
    public static final double SHOOT_READY_RPM_TOLERANCE = 65.0;
    /**
     * Scale the hub velocity F with battery voltage in Auto, like TeleOp V2 (Robot.SHOOTER_F is given at
     * Robot.SHOOTER_F_REFERENCE_VOLTS). Without it the flywheel held ~50 RPM under target on a sagging
     * battery (2026-12-05 run log: 3000 of 3056). false = fixed F as before.
     */
    public static final boolean SHOOTER_VOLTAGE_COMPENSATION = true;
    // Same as TeleOp V2 (2026-11-29): the transmission holds the next ball while the flywheel is
    // recovering (BOOST) or more than Robot.FEED_OVERSPEED_RPM over target. A 3-ball burst took
    // ~1.0-1.05 s with this in TeleOp, inside the 1.6 s / 2.0 s feed windows. false = constant feed.
    // OFF since 2026-12-02 (team request, much heavier flywheel), same as TeleOp V2.
    public static boolean FEED_WAIT_FOR_FLYWHEEL = false;
    /**
     * COLLECT uses TeleOp V2's collecting powers (Robot.INTAKE_COLLECT_POWER / TRANSMISSION_COLLECT_POWER,
     * then the BALL_SEEN powers once the ball sensor sees a ball) instead of full power (team request
     * 2026-12-03). false = intake and transmission at full power while collecting, as before.
     */
    public static boolean COLLECT_AT_TELEOP_POWERS = true;
    // Same as TeleOp V2 (2026-11-29): odometry aims the turret; with 2+ tags of the aimed CELL in
    // view the Limelight centers it on the tag cluster, back to odometry 300 ms after they leave.
    // false = odometry only (the pre-2026-11-29 AutoPath behavior).
    public static final boolean VISION_LOCK = true;
    public static final double SHOOT_READY_STABLE_SECONDS = 0.30;
    // Minimum time stopped at a shooting spot before feeding, so the turret settles after the chassis stops.
    public static final double SHOOT_MIN_SPINUP_SECONDS = 0.30;
    public static final double SHOOT_READY_MAX_SAMPLE_GAP_SECONDS = 0.15;
    public static final int SHOOT_READY_MIN_SAMPLES = 5;
    public static final double SHOOT_READY_TARGET_CHANGE_RPM = 25.0;
    // Gate servo travel time: command OPEN, wait this long, THEN start intake + transmission.
    // Feeding into a gate that is still moving scrubs speed off the first ball.
    public static final double GATE_OPEN_WAIT_SECONDS = 0.25;
    // With the intake always on (AutoPath), the transmission has been packing balls against the
    // closed gate. For the first part of the gate-open wait, run it briefly OUTWARD to take that
    // load off the gate so the servo can open freely. Feeding waits until it ends. Time and power
    // are shared with TeleOp V2 (Robot.GATE_RELIEF_MS / GATE_RELIEF_POWER); 0 ms disables it.
    public static final double GATE_RELIEF_SECONDS = Robot.GATE_RELIEF_MS / 1000.0;
    public static final double GATE_RELIEF_TRANSMISSION_POWER = Robot.GATE_RELIEF_POWER;
    // No fresh aimed tag by this long after a volley starts: shoot at the calibrated-table RPM
    // (latest filtered tag distance, or the 3215 RPM no-tag default) once the flywheel is stable.
    public static final double SHOOT_AIM_GRACE_SECONDS = 2.0;
    // ...but while the turret is still turning toward a known or visible HIVE (PRE-AIM, UNWIND,
    // TRACK or REACQUIRE, i.e. anything but a blind sweep), keep the
    // gate closed until SHOOT_FORCE_FEED_SECONDS: the 2nd volley used to fire mid-turn.
    // HIVE memory: a sighting counts only when the chassis has been still this long, slower than
    // these limits, and the turret is not slewing fast (camera latency would misplace the HIVE).
    // Where the turret points (clockwise degrees from the robot front) when it is zeroed with BACK
    // in INIT. The team zeros it pointing straight BACKWARD (180) at START, so the HIVE (behind
    // the robot) is near encoder 0. The HIVE memory converts encoder angles with this; assuming
    // 0 (forward) put the HIVE mirrored behind START and aimed volley 2 ~130 degrees off.
    public static final double TURRET_ZERO_DIRECTION_DEG = 180.0;
    public static final double HIVE_FIX_STILL_SECONDS = 0.25;
    public static final double HIVE_FIX_MAX_SPEED_IN_S = 3.0;
    public static final double HIVE_FIX_MAX_TURN_DEG_S = 5.0;
    public static final double HIVE_FIX_MAX_TURRET_DEG_S = 120.0;
    // Running average of the last ~N sightings (newer spots quickly outweigh odometry drift).
    public static final int HIVE_FIX_AVERAGE_SAMPLES = 20;
    // Flywheel still outside the +/-50 RPM band by now (e.g. low battery): feed anyway if it is
    // at least SHOOT_FORCE_MIN_RPM_FRACTION of target, instead of waiting for the hard backstop.
    public static final double SHOOT_FORCE_FEED_SECONDS = 3.5;
    public static final double SHOOT_FORCE_MIN_RPM_FRACTION = 0.85;
    // Calibrated RPM uses the median of the last N fresh tag-distance frames (one bad frame cannot
    // change the shot), and reuses that distance for at most DISTANCE_HOLD_SECONDS without a tag.
    public static final int DISTANCE_FILTER_SAMPLES = 5;
    public static final double DISTANCE_HOLD_SECONDS = 1.0;
    // AutoPath runs every segment at 85% (AutoPath.SPEED_FRACTION) except the two that drive into balls: path 2 (into the
    // four wall balls) and path 7 (FLOWER intake). Route speed there bats the balls away.
    public static final double PICKUP_SPEED_FRACTION = 0.35;
    public static final double PICKUP_MAX_VELOCITY_IN_S = 18.0;

    /** Commands before driving, alongside each path, and after each verified arrival. */
    public static final class Plan {
        public final BioBuzzAutoMechanisms.Action beforeFirstPath;
        public final BioBuzzAutoMechanisms.Action[] duringPath;
        public final BioBuzzAutoMechanisms.Action[] afterPath;
        public boolean movementOnly() {
            if (beforeFirstPath.kind!=BioBuzzAutoMechanisms.Kind.NONE) return false;
            for (int i=0;i<duringPath.length;i++) {
                if (duringPath[i].kind!=BioBuzzAutoMechanisms.Kind.NONE || afterPath[i].kind!=BioBuzzAutoMechanisms.Kind.NONE) return false;
            }
            return true;
        }
        public Plan(BioBuzzAutoMechanisms.Action before, BioBuzzAutoMechanisms.Action[] during,
                    BioBuzzAutoMechanisms.Action[] after) {
            if (before == null || during.length != BioBuzzAutoPaths.PATH_COUNT
                    || after.length != BioBuzzAutoPaths.PATH_COUNT) throw new IllegalArgumentException("Invalid plan");
            beforeFirstPath=before; duringPath=during.clone(); afterPath=after.clone();
            for (int i=0; i<duringPath.length; i++) {
                if (duringPath[i]==null || afterPath[i]==null) throw new IllegalArgumentException("Null action");
                if (duringPath[i].kind!=BioBuzzAutoMechanisms.Kind.NONE
                        && duringPath[i].kind!=BioBuzzAutoMechanisms.Kind.COLLECT) {
                    throw new IllegalArgumentException("Only intake is permitted during travel");
                }
                if (duringPath[i].kind==BioBuzzAutoMechanisms.Kind.COLLECT && duringPath[i].durationSeconds!=0) {
                    throw new IllegalArgumentException("Travel intake must be owned by path completion");
                }
                if (afterPath[i].kind==BioBuzzAutoMechanisms.Kind.COLLECT && afterPath[i].durationSeconds<=0) {
                    throw new IllegalArgumentException("Stationary intake needs a configured duration");
                }
            }
        }
    }

    public static BioBuzzAutoMechanisms.Action[] actions(boolean fullRoute) {
        if (fullRoute) return scoringPlan().afterPath;
        BioBuzzAutoMechanisms.Action[] result = new BioBuzzAutoMechanisms.Action[BioBuzzAutoPaths.PATH_COUNT];
        for (int i = 0; i < result.length; i++) result[i] = BioBuzzAutoMechanisms.Action.none();
        return result;
    }

    public static Plan scoringPlan() {
        BioBuzzAutoMechanisms.Action[] during=actions(false), after=actions(false);
        during[0]=BioBuzzAutoMechanisms.Action.intakeDuringPath(SEGMENT_TIMEOUT_S);
        after[1]=BioBuzzAutoMechanisms.Action.shoot(STAGED_BALL_COUNT, SHOOT_TIMEOUT_S);
        during[3]=BioBuzzAutoMechanisms.Action.intakeDuringPath(SEGMENT_TIMEOUT_S);
        after[3]=BioBuzzAutoMechanisms.Action.intakeFor(FLOWER_INTAKE_SECONDS, COLLECTION_TIMEOUT_S);
        after[4]=BioBuzzAutoMechanisms.Action.shoot(FLOWER_BALL_COUNT, SHOOT_TIMEOUT_S);
        // No flower lever is mapped or commanded. The user specified intake only.
        return new Plan(BioBuzzAutoMechanisms.Action.shoot(PRELOAD_BALL_COUNT, SHOOT_TIMEOUT_S), during, after);
    }

    public static Plan plan(boolean fullRoute) {
        return fullRoute ? scoringPlan() : new Plan(BioBuzzAutoMechanisms.Action.none(), actions(false), actions(false));
    }

    public static final double SEGMENT_TIMEOUT_S = 15.0;
    public static final double TURN_TIMEOUT_S = 5.0;
    public static final double AUTO_TIMEOUT_S = 27.0;
    public static final double NEAR_OBSTACLE_SPEED_IN_S = 18.0;
    public static final double NEAR_OBSTACLE_SPEED_FRACTION = 0.35;
    public static final double TRANSIT_SPEED_IN_S = 36.0;
    public static final double TRANSIT_SPEED_FRACTION = 0.60;
    public static final double POSITION_TOLERANCE_IN = 2.0;
    // Turn with enough room for the rectangle's diagonal, arrival tolerance, and a small nominal margin.
    public static final double PATH1_TURN_Y_IN = Math.hypot(ROBOT_LENGTH_IN, ROBOT_WIDTH_IN)/2
            + POSITION_TOLERANCE_IN + 0.25;
    public static final double HEADING_TOLERANCE_DEG = 3.0;
    public static final double SETTLED_SPEED_IN_S = 2.0;
    public static final double SETTLED_TURN_DEG_S = 8.0;
    public static final double SETTLE_TIME_S = 0.20;
    public static final int TELEMETRY_INTERVAL_MS = 100;

    private BioBuzzAutoConfig() { }

    public static String blockers(int pathCount, boolean fullRoute) {
        if (pathCount<1 || pathCount>BioBuzzAutoPaths.PATH_COUNT) return "Invalid path count";
        if (fullRoute && pathCount!=BioBuzzAutoPaths.PATH_COUNT) return "Full routine requires all five paths";
        if (pathCount>=4 && (!Double.isFinite(INTAKE_TIP_FORWARD_IN) || INTAKE_TIP_FORWARD_IN<=0
                || !Double.isFinite(INTAKE_TIP_LEFT_IN))) {
            return "Set INTAKE_TIP_FORWARD_IN: FLOWER point 4 is the intake tip, not robot center";
        }
        return "";
    }

    public static boolean hasMechanismActions() {
        return true; // Full route always includes the user's preload shot and two collection/shooting cycles.
    }

    public static boolean finite(Pose pose) {
        return pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
    }
    public static boolean finite(Velocity v) {
        return v != null && Double.isFinite(v.vx) && Double.isFinite(v.vy) && Double.isFinite(v.omega);
    }
    public static double headingErrorDegrees(Pose target, Pose current) {
        double delta = target.heading() - current.heading();
        return Math.toDegrees(Math.atan2(Math.sin(delta), Math.cos(delta)));
    }
    public static double distance(Pose target, Pose current) { return Math.hypot(target.x()-current.x(), target.y()-current.y()); }
    public static boolean atPose(Pose current, Pose target) {
        return finite(current) && finite(target) && distance(target,current) <= POSITION_TOLERANCE_IN
                && Math.abs(headingErrorDegrees(target,current)) <= HEADING_TOLERANCE_DEG;
    }
    public static boolean settled(Velocity v) {
        return finite(v) && Math.hypot(v.vx,v.vy) <= SETTLED_SPEED_IN_S
                && Math.abs(Math.toDegrees(v.omega)) <= SETTLED_TURN_DEG_S;
    }
}
