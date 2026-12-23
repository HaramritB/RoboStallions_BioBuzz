package org.firstinspires.ftc.teamcode.v2;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.Locale;

/**
 * Whole-robot aim (2026-12-22, replaces the removed turret): turns the chassis until the HIVE's
 * AprilTags are centered in the fixed Limelight. The driver keeps driving and strafing meanwhile.
 *
 * Each new camera frame sets a heading goal: the Pinpoint heading when the picture was taken, minus the
 * tag offset (tx). The turn then runs on the Pinpoint heading every loop, so the camera's delay does not
 * make the robot swing past the tags, and balls blinking the tags out mid-volley do not stop the aim.
 *
 * The right stick always wins: turning with it switches the alignment off. With no tags in view the
 * driver steers as usual until they are.
 *
 * Pure logic (no hardware calls). Turn powers and errors are clockwise-positive, like Robot.drive.
 */
public final class RobotAlignV2 {

    // Starting values from a simulated drivetrain, NOT tuned on the robot yet. See V2.md.
    /** Turn power per degree of error. Lower it if the robot swings back and forth. */
    public static double KP = 0.025;
    /** Turn power taken off per deg/s of turning. Raise it if the robot overshoots. */
    public static double KD = 0.005;
    /** Power that just overcomes wheel friction. Raise it if the robot stops short of center. */
    public static double KS = 0.10;
    public static double MAX_POWER = 0.60;
    /**
     * Degrees to aim right (+) or left (-) of the tag center, for a camera and shooter that do not
     * point exactly the same way. Find it with the D-pad nudge, then copy the telemetry value here.
     */
    public static double AIM_OFFSET_DEG = 0.0;
    /** D-pad left/right step while aligning, degrees. */
    public static double NUDGE_DEG = 2.0;

    /** Centered: error within CENTERED_DEG and nearly stopped. It turns again beyond RESUME_DEG. */
    public static double CENTERED_DEG = 1.0;
    public static double RESUME_DEG = 2.0;
    public static double CENTERED_RATE_DEG_S = 15.0;
    /** With the tags out of view, hold the last goal until the robot has moved this far. */
    public static double HOLD_MOVE_IN = 3.0;
    /** Right stick travel that takes the turning back from the alignment. */
    public static double STICK_CANCEL = 0.15;

    public boolean active;
    /** True while the robot points at the tags and has settled. */
    public boolean centered;
    /** Clockwise turn still needed, degrees; NaN without a goal. */
    public double errorDeg = Double.NaN;
    public double nudgeDeg;
    public String state = "OFF";

    private boolean stickReleased;

    private double goalHeadingRad = Double.NaN;
    private double goalXIn, goalYIn;
    private boolean goalFromCenter;

    // Recent headings, to look up the one at the moment a frame was captured.
    private static final int HISTORY = 64;
    private final double[] timeMs = new double[HISTORY];
    private final double[] headingRad = new double[HISTORY];
    private int samples, next;

    public void toggle() {
        boolean on = !active;
        off();
        active = on;
    }

    public void off() {
        active = centered = goalFromCenter = stickReleased = false;
        goalHeadingRad = errorDeg = Double.NaN;
        state = "OFF";
    }

    /** The Pinpoint pose jumped (re-localize): headings from before it no longer mean anything. */
    public void poseReset() {
        off();
        samples = next = 0;
    }

    /** D-pad left/right taps shift the aim while aligning; kept until clearNudge(). */
    public void nudge(boolean left, boolean right) {
        if (left == right) return;
        nudgeDeg += right ? NUDGE_DEG : -NUDGE_DEG;
        centered = false; // Move now, even if the shift is inside RESUME_DEG.
    }

    public void clearNudge() {
        nudgeDeg = 0;
        centered = false;
    }

    /**
     * Call once per loop after readPinpoint() and readVision().
     * @return the turn power for Robot.drive: the alignment's, or the driver's stick * stickScale.
     */
    public double turn(double nowMs, RobotV2 v2, double stick, double stickScale) {
        double driver = stick * stickScale;
        if (v2.poseValid) remember(nowMs, v2.headingRad);
        if (!active) return driver;

        // A stick still held from before Y keeps steering; after one release, using it cancels.
        if (Math.abs(stick) > STICK_CANCEL) {
            if (stickReleased) off();
            else state = "WAITING: release the right stick";
            centered = false;
            return driver;
        }
        stickReleased = true;

        if (!v2.poseValid) {
            goalHeadingRad = errorDeg = Double.NaN;
            centered = false;
            state = "NO PINPOINT: steer by hand";
            return driver;
        }
        if (v2.frameFresh && v2.frameAgeMs >= 0 && v2.frameAgeMs < Robot.LIMELIGHT_STALE_MS) observe(nowMs, v2);
        if (!holding(v2)) {
            goalHeadingRad = errorDeg = Double.NaN;
            centered = false;
            state = "NO TAGS: steer until the camera sees our HIVE";
            return driver;
        }

        errorDeg = Math.toDegrees(wrap(v2.headingRad - goalHeadingRad)) + AIM_OFFSET_DEG + nudgeDeg;
        double rateDegS = -Math.toDegrees(v2.omegaRadS);
        double error = Math.abs(errorDeg);
        centered = centered ? error <= RESUME_DEG
                : error <= CENTERED_DEG && Math.abs(rateDegS) <= CENTERED_RATE_DEG_S;
        state = centered ? "CENTERED" : "TURNING";
        if (centered) return 0; // The drive motors brake.
        double power = KP * errorDeg - KD * rateDegS + (error > CENTERED_DEG ? Math.copySign(KS, errorDeg) : 0);
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, power));
    }

    private void observe(double nowMs, RobotV2 v2) {
        // Two or more tags give the true cluster center. One tag is up to ~4 deg off to the side, so it
        // only starts a turn; it never replaces a center that is still held.
        boolean center = Double.isFinite(v2.hive.centerTxDeg);
        if (!center && goalFromCenter && holding(v2)) return;
        double tx = center ? v2.hive.centerTxDeg : v2.hive.txDeg;
        if (!Double.isFinite(tx)) return;
        goalHeadingRad = headingAt(nowMs - v2.frameAgeMs) - Math.toRadians(tx);
        goalXIn = v2.xIn;
        goalYIn = v2.yIn;
        goalFromCenter = center;
    }

    /** The goal is a direction, so it is only right near where it was measured. */
    private boolean holding(RobotV2 v2) {
        return Double.isFinite(goalHeadingRad) && Math.hypot(v2.xIn - goalXIn, v2.yIn - goalYIn) <= HOLD_MOVE_IN;
    }

    private void remember(double nowMs, double heading) {
        timeMs[next] = nowMs;
        headingRad[next] = heading;
        next = (next + 1) % HISTORY;
        samples = Math.min(samples + 1, HISTORY);
    }

    /** Heading at a past time, interpolated; clamped to the oldest and newest samples. */
    private double headingAt(double when) {
        int newer = (next - 1 + HISTORY) % HISTORY;
        if (when >= timeMs[newer]) return headingRad[newer];
        for (int i = 1; i < samples; i++) {
            int older = (newer - 1 + HISTORY) % HISTORY;
            if (when >= timeMs[older]) {
                double fraction = (when - timeMs[older]) / (timeMs[newer] - timeMs[older]);
                return headingRad[older] + fraction * wrap(headingRad[newer] - headingRad[older]);
            }
            newer = older;
        }
        return headingRad[newer];
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    public String telemetry() {
        if (!active) return "OFF (Y turns the robot to the HIVE tags)";
        return state + (Double.isFinite(errorDeg) ? String.format(Locale.US, " %+.1f deg", errorDeg) : "")
                + String.format(Locale.US, "; AIM_OFFSET_DEG %+.1f (D-pad left/right)", AIM_OFFSET_DEG + nudgeDeg);
    }
}
