package org.firstinspires.ftc.teamcode;

/**
 * Camera drift correction for odometry aiming (2026-11-28).
 *
 * How the top DECODE teams combine odometry and a Limelight: odometry drives the aim every loop and
 * the camera only corrects the pose estimate. Meta^Infinity (#5) blends each camera fix into the
 * odometry x/y with a small Kalman filter and keeps the result as an offset; RevAmped runs a
 * Kalman filter over x, y and heading fed by the BEARING to a landmark (turret angle + tag offset),
 * which works with a camera that turns with the turret.
 *
 * This is that filter for our turret-mounted Limelight. The state is a correction (dx, dy, dHeading)
 * added to the raw odometry pose. Each fresh frame of one CELL's tag cluster gives the measured
 * bearing to that CELL relative to the robot front: -(turret angle + tag offset), both clockwise.
 * Only the bearing is used (no camera distance: the tags sit far above the camera on a tilting
 * HIVE, so straight-line distance would need camera height and tilt). The landmark is where the
 * VISIBLE tags are (FieldGeometry.tagLandmarkIn), not the CELL center: the four tags span 9 in, so
 * one visible tag used to bias the fix by up to 4.5 in (2026-11-28 camera log). The correction persists when
 * the tags leave view, and a re-localize resets it.
 */
public final class CameraPoseCorrector {

    public static boolean ENABLED = true;
    /** Camera bearing noise, degrees (one standard deviation). */
    public static double BEARING_SIGMA_DEG = 1.5;
    /** Position uncertainty growth: per inch the robot travels and per second, inches squared. */
    public static double Q_POS_PER_IN = 0.02;
    public static double Q_POS_PER_S = 0.02;
    /** Heading uncertainty growth per second, degrees squared (the Pinpoint IMU drifts slowly). */
    public static double Q_HEADING_DEG2_PER_S = 0.002;
    /** Starting / post-reset uncertainty. */
    public static double INITIAL_POS_VAR_IN2 = 4.0;
    public static double INITIAL_HEADING_VAR_DEG2 = 1.0;
    /** A fix that disagrees with the corrected pose by more than this is rejected as a bad frame. */
    public static double MAX_INNOVATION_DEG = 12.0;
    /**
     * Drift recovery (2026-12-04): a single far-off frame is still rejected, but when this many steady
     * frames in a row are all rejected and agree with each other within RECOVER_SPREAD_DEG, the error
     * is real (odometry drifted, e.g. after a fast spin), so the filter re-centres on it instead of
     * rejecting every frame for the rest of the match. 2026-12-04 run log: 1,239 frames 14-19 deg off
     * were rejected and the turret swung ~13 deg every time the vision lock dropped.
     */
    public static boolean RECOVER_FROM_DRIFT = true;
    public static int RECOVER_FRAMES = 15;
    public static double RECOVER_SPREAD_DEG = 3.0;
    /** Uncertainty set just before re-centring, so the next fix moves the pose most of the way. */
    public static double RECOVER_HEADING_SIGMA_DEG = 20.0;
    public static double RECOVER_POS_SIGMA_IN = 6.0;
    /** Only use frames while the chassis and turret are slow and the frame is recent. */
    // Tightened 2026-11-28: a frame taken with the turret at 85 deg/s and ~50 ms latency was 4+ deg off.
    public static double MAX_SPEED_IN_S = 10.0;
    public static double MAX_TURN_DEG_S = 30.0;
    public static double MAX_TURRET_DEG_S = 15.0;
    public static double MAX_FRAME_AGE_MS = 150.0;
    /**
     * Multiplies the turret-frame tag offset (Robot.visionErrorDegrees / RobotV2.visionErrorDeg,
     * meant to be clockwise). Check on the field: nudge the aim 4 deg right with the D-pad; the
     * `Camera fix` telemetry tag offset must read about -4. If it reads +4, set this to -1.
     */
    public static double TAG_OFFSET_SIGN = 1.0;
    /** Never trust a bearing taken closer than this to the CELL (geometry gets ill-conditioned). */
    public static double MIN_RANGE_IN = 18.0;

    private double dx, dy, dth;
    private final double[][] p = new double[3][3];
    public int fixes, rejected, recoveries;
    /** Current run of consecutive rejected frames that agree with each other (drift recovery). */
    private int streak;
    private double streakMinDeg = Double.NaN, streakMaxDeg = Double.NaN;
    /** Last bearing compared (relative to the robot front, CCW degrees), for the camera log. */
    public double lastMeasuredDeg = Double.NaN, lastPredictedDeg = Double.NaN, lastInnovationDeg = Double.NaN;
    public String status = "no camera fix yet";

    public CameraPoseCorrector() {
        reset();
    }

    /** Clear the correction (a re-localize put the odometry back on truth). */
    public void reset() {
        dx = dy = dth = 0;
        for (double[] row : p) java.util.Arrays.fill(row, 0);
        streak = 0;
        streakMinDeg = streakMaxDeg = Double.NaN;
        p[0][0] = p[1][1] = INITIAL_POS_VAR_IN2;
        p[2][2] = Math.toRadians(Math.sqrt(INITIAL_HEADING_VAR_DEG2)) * Math.toRadians(Math.sqrt(INITIAL_HEADING_VAR_DEG2));
        status = "reset";
    }

    /** Odometry uncertainty grows with distance travelled and time. */
    public void predict(double movedIn, double dtS) {
        if (!Double.isFinite(movedIn) || movedIn < 0) movedIn = 0;
        if (!Double.isFinite(dtS) || dtS < 0) dtS = 0;
        double q = Q_POS_PER_IN * movedIn + Q_POS_PER_S * dtS;
        p[0][0] += q;
        p[1][1] += q;
        p[2][2] += Math.toRadians(1) * Math.toRadians(1) * Q_HEADING_DEG2_PER_S * dtS;
    }

    public double x(double odomX) { return odomX + dx; }
    public double y(double odomY) { return odomY + dy; }
    public double heading(double odomHeadingRad) { return odomHeadingRad + dth; }
    public double dxIn() { return dx; }
    public double dyIn() { return dy; }
    public double dHeadingDeg() { return Math.toDegrees(dth); }

    /**
     * One camera bearing to a CELL at field (cellX, cellY).
     *
     * @param odomX, odomY, odomHeadingRad raw odometry pose (Pedro frame, CCW radians)
     * @param turretPhysicalDeg turret angle clockwise from the robot front
     * @param tagOffsetDegCw    tag offset from the camera center, clockwise (turret-frame error)
     * @param turretForwardIn   turret axis offset along the robot front (negative = behind center)
     * @return true if the fix was applied
     */
    public boolean addBearing(double odomX, double odomY, double odomHeadingRad, double turretPhysicalDeg,
                              double tagOffsetDegCw, double turretForwardIn, double cellX, double cellY) {
        if (!ENABLED) { status = "disabled"; return false; }
        if (!Double.isFinite(odomX) || !Double.isFinite(odomY) || !Double.isFinite(odomHeadingRad)
                || !Double.isFinite(turretPhysicalDeg) || !Double.isFinite(tagOffsetDegCw)) {
            status = "invalid inputs";
            return false;
        }
        double heading = odomHeadingRad + dth;
        double px = odomX + dx + turretForwardIn * Math.cos(heading);
        double py = odomY + dy + turretForwardIn * Math.sin(heading);
        double ex = cellX - px, ey = cellY - py;
        double r2 = ex * ex + ey * ey;
        if (r2 < MIN_RANGE_IN * MIN_RANGE_IN) { status = "too close to the CELL"; return false; }
        // Relative bearing (CCW from the robot front): measured vs predicted.
        double measured = -Math.toRadians(turretPhysicalDeg + TAG_OFFSET_SIGN * tagOffsetDegCw);
        double predicted = Math.atan2(ey, ex) - heading;
        double innovation = wrap(measured - predicted);
        lastMeasuredDeg = Math.toDegrees(measured);
        lastPredictedDeg = Math.toDegrees(wrap(predicted));
        lastInnovationDeg = Math.toDegrees(innovation);
        double innovationDeg = Math.toDegrees(innovation);
        boolean recovering = false;
        if (Math.abs(innovationDeg) > MAX_INNOVATION_DEG) {
            boolean agrees = streak > 0 && Math.max(streakMaxDeg, innovationDeg) - Math.min(streakMinDeg, innovationDeg)
                    <= RECOVER_SPREAD_DEG;
            if (agrees) {
                streak++;
                streakMinDeg = Math.min(streakMinDeg, innovationDeg);
                streakMaxDeg = Math.max(streakMaxDeg, innovationDeg);
            } else {
                streak = 1;
                streakMinDeg = streakMaxDeg = innovationDeg;
            }
            if (!RECOVER_FROM_DRIFT || streak < RECOVER_FRAMES) {
                rejected++;
                status = String.format(java.util.Locale.US, "rejected frame (%.1f deg off, %d/%d agree)",
                        innovationDeg, streak, RECOVER_FRAMES);
                return false;
            }
            // Many steady frames agree: the odometry really is off. Open up the uncertainty and re-centre.
            recovering = true;
            recoveries++;
            double headingVar = Math.toRadians(RECOVER_HEADING_SIGMA_DEG) * Math.toRadians(RECOVER_HEADING_SIGMA_DEG);
            double posVar = RECOVER_POS_SIGMA_IN * RECOVER_POS_SIGMA_IN;
            for (double[] row : p) java.util.Arrays.fill(row, 0);
            p[0][0] = p[1][1] = posVar;
            p[2][2] = headingVar;
        }
        streak = 0;
        streakMinDeg = streakMaxDeg = Double.NaN;
        // Jacobian of the predicted bearing wrt (dx, dy, dHeading).
        double[] h = {ey / r2, -ex / r2, -1};
        double[] ph = new double[3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) ph[i] += p[i][j] * h[j];
        double r = Math.toRadians(BEARING_SIGMA_DEG);
        double s = h[0] * ph[0] + h[1] * ph[1] + h[2] * ph[2] + r * r;
        double[] k = {ph[0] / s, ph[1] / s, ph[2] / s};
        dx += k[0] * innovation;
        dy += k[1] * innovation;
        dth += k[2] * innovation;
        // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T.
        double[][] a = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) a[i][j] = (i == j ? 1 : 0) - k[i] * h[j];
        double[][] ap = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int m = 0; m < 3; m++) ap[i][j] += a[i][m] * p[m][j];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
            double v = 0;
            for (int m = 0; m < 3; m++) v += ap[i][m] * a[j][m];
            p[i][j] = v + k[i] * k[j] * r * r;
        }
        fixes++;
        status = recovering
                ? String.format(java.util.Locale.US, "re-centred after %d agreeing frames (%.1f deg off)", RECOVER_FRAMES, innovationDeg)
                : String.format(java.util.Locale.US, "fix #%d (%.1f deg)", fixes, innovationDeg);
        return true;
    }

    /** Frame and motion gates shared by AutoPath and TeleOp. */
    public static boolean steadyEnough(double speedInS, double turnDegS, double turretDegS, double frameAgeMs) {
        return Double.isFinite(speedInS) && speedInS <= MAX_SPEED_IN_S
                && (!Double.isFinite(turnDegS) || Math.abs(turnDegS) <= MAX_TURN_DEG_S)
                && (!Double.isFinite(turretDegS) || Math.abs(turretDegS) <= MAX_TURRET_DEG_S)
                && Double.isFinite(frameAgeMs) && frameAgeMs >= 0 && frameAgeMs <= MAX_FRAME_AGE_MS;
    }

    /**
     * Which CELL a tag cluster is on: the low-id cluster of each HIVE (blue 38-41, red 30-33) is on
     * the far CELL, the high-id cluster (blue 42-45, red 34-37) on the START-side CELL. Blue was
     * verified on the field 2026-11-28. Red was mapped the other way (34-37 far) until 2026-12-06,
     * when both red match logs showed 34-37 seen only from the START half and 30-33 only from the far
     * half: on red the vision lock never engaged and every camera "fix" used the wrong CELL.
     */
    public static boolean clusterIsFarCell(int tagId) {
        return (tagId >= 38 && tagId <= 41) || (tagId >= 30 && tagId <= 33);
    }

    static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}
