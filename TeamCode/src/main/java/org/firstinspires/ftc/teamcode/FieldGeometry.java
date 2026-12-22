package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.autonomous.BioBuzzAutoConfig;

/**
 * Field geometry for odometry-based shot distance to our HIVE CELL, shared by AutoPath and
 * TeleOp V2.
 *
 * Coordinates are the robot's own Pedro frame: origin at the field corner behind START, inches.
 * Red and blue run the same AutoPath from the same START in their own frame and the field is
 * 180-degree symmetric, so our HIVE is in the same place for both alliances.
 *
 * Official BIOBUZZ manual: the HIVE structure sits in the field center; the red and blue HIVES are
 * 25.5 in apart center-to-center; each HIVE's two CELLS are 18.84 in apart, one facing the audience
 * side and one the opposite side. On the field (2026-11-23) the +x HIVE turned out to be the
 * opponent's (red) one: our HIVE is on the -x side of center.
 */
public final class FieldGeometry {
    private FieldGeometry() { }

    /**
     * Inside size of the field. The AutoPath HIVE estimate (y = 70.7) points to ~141 in, not Pedro's
     * nominal 144. Change it if your field measures differently.
     */
    public static double FIELD_SIZE_IN = 141.0;
    /** Our HIVE center is this far from the field center in x (half the official 25.5 in). */
    public static double HIVE_HALF_SPACING_IN = 25.5 / 2;
    /**
     * Which side of center our HIVE is on in x: -1 (the -x side). A field test on 2026-11-23 with +1
     * aimed at the red HIVE; the old camera-era estimate had the side mirrored.
     */
    public static double OUR_HIVE_SIDE_X = -1;
    /**
     * Our HIVE's measured x correction (2026-11-28 camera log: 7 stationary spots after a park-corner
     * re-localize, tags triangulated to 0.35 deg rms). The far CELL's four tags are centered at
     * x = 56.3 in this frame, 1.45 in toward -x from the manual estimate; the tags are centered on
     * their CELL, so the aim uses it too. Set to 0 to go back to the manual estimate.
     */
    public static double HIVE_X_MEASURED_OFFSET_IN = -1.45;
    /** Each CELL is this far from its HIVE center in y (START side and far side). */
    public static double CELL_HALF_SPACING_IN = 18.84 / 2;
    /** The aim switches CELLS only after the robot is this far past the center line. */
    public static double CELL_SWITCH_HYSTERESIS_IN = 3.0;
    /**
     * The RPM table was measured with the Limelight's STRAIGHT-LINE camera-to-tag distance. With tags
     * in view the shot uses that camera distance directly (2026-11-28). Without tags, the odometry
     * floor range is converted to the same straight-line measure with this height of the tags above
     * the camera. It is learned on the field whenever a camera distance and an odometry range are
     * available together; this is only the starting value (measure the camera lens height to refine).
     */
    public static double SHOT_HEIGHT_IN = 40.0;
    private static double learnedShotHeightIn = Double.NaN;
    private static int shotHeightSamples;

    /** Tag height above the camera used for the odometry fallback: learned if available, else default. */
    public static double shotHeightIn() {
        return Double.isFinite(learnedShotHeightIn) ? learnedShotHeightIn : SHOT_HEIGHT_IN;
    }

    public static int shotHeightSamples() { return shotHeightSamples; }

    /** Learn the tag height above the camera from a camera distance (m) and the odometry range (in). */
    public static void learnShotHeight(double cameraDistanceM, double rangeIn) {
        if (!Double.isFinite(cameraDistanceM) || !Double.isFinite(rangeIn) || rangeIn <= 0) return;
        double d = cameraDistanceM / 0.0254;
        if (d <= rangeIn) return;
        double h = Math.sqrt(d * d - rangeIn * rangeIn);
        if (h < 5 || h > 80) return; // Implausible (bad frame or bad pose).
        learnedShotHeightIn = Double.isFinite(learnedShotHeightIn) ? 0.9 * learnedShotHeightIn + 0.1 * h : h;
        shotHeightSamples++;
    }

    /** Forget the learned height (tests). */
    public static void resetLearnedShotHeight() {
        learnedShotHeightIn = Double.NaN;
        shotHeightSamples = 0;
    }

    /**
     * Shooter reference point: centered left-right, 145.086 mm from the back of the robot (measured
     * 2026-11-23). The robot is 423.17683 mm long, so it is 2.62 in BEHIND the robot center.
     */
    public static final double SHOOTER_FROM_BACK_IN = 145.086 / 25.4;
    public static double shooterForwardOffsetIn() {
        return SHOOTER_FROM_BACK_IN - BioBuzzAutoConfig.ROBOT_LENGTH_IN / 2;
    }

    /** Floor range (in) from the shooter position to the aimed CELL, or NaN if pose is invalid. */
    public static double rangeToCellIn(double xIn, double yIn, double headingRad, boolean farCell) {
        if (!Double.isFinite(xIn) || !Double.isFinite(yIn) || !Double.isFinite(headingRad)) return Double.NaN;
        double offset = shooterForwardOffsetIn();
        double sx = xIn + offset * Math.cos(headingRad);
        double sy = yIn + offset * Math.sin(headingRad);
        return Math.hypot(hiveXIn() - sx, cellYIn(farCell) - sy);
    }

    public static double centerIn() { return FIELD_SIZE_IN / 2; }

    public static double hiveXIn() {
        return centerIn() + OUR_HIVE_SIDE_X * HIVE_HALF_SPACING_IN + HIVE_X_MEASURED_OFFSET_IN;
    }

    /**
     * AprilTag geometry on our HIVE, measured from the 2026-11-28 camera log. Each CELL's four tags
     * sit in a row on the CELL's outer face, this far from the HIVE center in y (the CELL center
     * itself is CELL_HALF_SPACING_IN): the far tags triangulated to y = 85.1.
     */
    public static double TAG_ROW_HALF_SPACING_IN = 14.6;
    /**
     * Blue far (AUDIENCE) cluster, tags 38, 39, 40, 41: x offsets from hiveXIn(). The row is
     * symmetric (+-1.9 in inner pair, +-4.45 in outer pair). Only these four were seen from enough
     * spots to place each tag; other clusters are used only when all four tags are in view (their
     * average is then the cluster center whatever the tag order).
     */
    static final double[] BLUE_FAR_TAG_X_OFFSETS_IN = {4.4, 1.9, -1.9, -4.5};
    static final int BLUE_FAR_FIRST_TAG = 38;

    /** Field position of one tag when it has been measured, else null. */
    public static double[] tagPositionIn(int id) {
        int i = id - BLUE_FAR_FIRST_TAG;
        if (i < 0 || i >= BLUE_FAR_TAG_X_OFFSETS_IN.length) return null;
        return new double[]{hiveXIn() + BLUE_FAR_TAG_X_OFFSETS_IN[i], centerIn() + TAG_ROW_HALF_SPACING_IN};
    }

    /** Center of a CELL's tag row (far or START side). */
    public static double[] tagClusterCenterIn(boolean far) {
        return new double[]{hiveXIn(), centerIn() + (far ? TAG_ROW_HALF_SPACING_IN : -TAG_ROW_HALF_SPACING_IN)};
    }

    /**
     * Where the camera's average tx over these visible tags of one cluster points: the average of
     * their measured positions, or the cluster center when all four are visible, else null (a partial
     * view of a cluster whose tag layout is not measured would bias the fix by up to 4.5 in).
     */
    public static double[] tagLandmarkIn(int[] visibleIds, boolean far) {
        if (visibleIds == null || visibleIds.length == 0) return null;
        double sx = 0, sy = 0;
        boolean allKnown = true;
        for (int id : visibleIds) {
            double[] p = tagPositionIn(id);
            if (p == null) { allKnown = false; break; }
            sx += p[0];
            sy += p[1];
        }
        if (allKnown) return new double[]{sx / visibleIds.length, sy / visibleIds.length};
        java.util.Set<Integer> distinct = new java.util.HashSet<>();
        for (int id : visibleIds) distinct.add(id);
        return distinct.size() >= 4 ? tagClusterCenterIn(far) : null;
    }

    /** CELL on the START half (y < center) or on the far half. */
    public static double cellYIn(boolean farHalf) {
        return centerIn() + (farHalf ? CELL_HALF_SPACING_IN : -CELL_HALF_SPACING_IN);
    }

    /**
     * Which CELL to aim at for a robot at {@code y}: the one on its half of the field. With
     * {@code chosen} false (first call) it picks by the center line; after that it switches only
     * once the robot is CELL_SWITCH_HYSTERESIS_IN past the line, so it never flickers.
     */
    public static boolean aimFarCell(double y, boolean currentlyFar, boolean chosen) {
        double c = centerIn();
        if (!chosen) return y >= c;
        if (currentlyFar && y < c - CELL_SWITCH_HYSTERESIS_IN) return false;
        if (!currentlyFar && y > c + CELL_SWITCH_HYSTERESIS_IN) return true;
        return currentlyFar;
    }

    /** Odometry fallback shot distance (m): floor range (in) -> the table's straight-line camera distance. */
    public static double shotDistanceM(double rangeIn) {
        return Double.isFinite(rangeIn) ? Math.hypot(rangeIn, shotHeightIn()) * 0.0254 : Double.NaN;
    }

    /** Re-localizing is only accepted with the robot facing the far wall within this many degrees. */
    public static double RELOCALIZE_MAX_HEADING_ERROR_DEG = 30.0;

    /**
     * Park-corner pose for re-localizing (decided 2026-11-25): the corner next to the parking zone
     * (x = 0 wall, far wall), the same for both alliances, with the robot pressed square into it
     * FACING THE FAR WALL (90 deg), as it sits at the FLOWER and when parked. The robot's width runs
     * along x and its length along y.
     */
    public static double[] parkCornerPose() {
        return new double[]{BioBuzzAutoConfig.ROBOT_WIDTH_IN / 2,
                FIELD_SIZE_IN - BioBuzzAutoConfig.ROBOT_LENGTH_IN / 2, Math.PI / 2};
    }

    /** Heading error from facing the far wall (90 deg), degrees in [0, 180]. */
    public static double headingErrorFromFarWallDeg(double headingRad) {
        double d = Math.toDegrees(headingRad) - 90;
        d -= 360 * Math.floor((d + 180) / 360);
        return Math.abs(d);
    }
}
