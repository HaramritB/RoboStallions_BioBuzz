package org.firstinspires.ftc.teamcode.v2;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.List;

/**
 * Picks the HIVE CELL to aim at from one Limelight frame.
 *
 * Each alliance HIVE has two CELLS, one at each end, and each CELL carries its own cluster of
 * four AprilTags (RED 30-33 and 34-37, BLUE 38-41 and 42-45). Only the upward-facing CELL scores,
 * and the two CELLS swap every time the HIVE tips. The original code averaged every alliance
 * tag, so a frame showing both clusters aimed between the CELLS. This picks one cluster.
 *
 * With one cluster visible it is used. With both visible, the cluster that sits higher in the
 * image (by mean ty) is the upward CELL. A small hysteresis keeps the choice from flickering.
 */
public final class HiveTargetV2 {

    /**
     * +1 if a larger Limelight ty means higher on the field (normal camera mounting).
     * Set to -1 if the camera image is upside down. Verify with the "HIVE cell" telemetry:
     * with both clusters in view, it must name the CELL that is physically up.
     */
    public static double UP_CELL_TY_SIGN = 1.0;
    /** The other cluster must look this much higher (degrees of ty) before the choice switches. */
    public static double CELL_SWITCH_TY_MARGIN_DEG = 1.0;

    public enum Cell { NONE, LOW_IDS, HIGH_IDS }

    /** One detected tag. distanceM is NaN when the frame has no pose for it. */
    public static final class Tag {
        public final int id;
        public final double txDeg;
        public final double tyDeg;
        public final double distanceM;

        public Tag(int id, double txDeg, double tyDeg, double distanceM) {
            this.id = id;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.distanceM = distanceM;
        }
    }

    // Results of the latest update.
    public Cell cell = Cell.NONE;
    public double txDeg = Double.NaN;
    /**
     * tx of the chosen cluster's CENTER, estimated from two or more visible tags (NaN with fewer).
     * The four tags sit in a symmetric row; their positions along it, as fractions of the outer
     * tag's offset, are CLUSTER_ROW_FRACTION by id order (both clusters measured 2026-11-28: inner
     * pair at 0.42-0.43 of the outer pair). Fitting tx = center + scale * fraction removes the bias of
     * averaging a partial view, which was up to ~5 deg with only the outer tags in view.
     */
    public double centerTxDeg = Double.NaN;
    public double distanceM = Double.NaN;
    public int distanceTagId = -1;
    public int tagsUsed;
    public int lowCount;
    public int highCount;
    public double lowTyDeg = Double.NaN;
    public double highTyDeg = Double.NaN;
    public boolean bothCellsVisible;

    private Cell lastChoice = Cell.NONE;

    public static int firstId(Robot.Alliance alliance) {
        return alliance == Robot.Alliance.RED ? Robot.RED_TAG_MIN : Robot.BLUE_TAG_MIN;
    }

    static final double[] CLUSTER_ROW_FRACTION = {1.0, 0.42, -0.42, -1.0};

    /** Least-squares cluster-center tx from tags at known row fractions; NaN unless 2+ distinct tags. */
    static double clusterCenterTx(double[] fractions, double[] tx, int n) {
        if (n < 2) return Double.NaN;
        double ms = 0, mt = 0;
        for (int i = 0; i < n; i++) { ms += fractions[i]; mt += tx[i]; }
        ms /= n;
        mt /= n;
        double sst = 0, sss = 0;
        for (int i = 0; i < n; i++) {
            sst += (fractions[i] - ms) * (tx[i] - mt);
            sss += (fractions[i] - ms) * (fractions[i] - ms);
        }
        if (sss < 1e-9) return Double.NaN; // Same tag twice: no spread to fit.
        return mt - (sst / sss) * ms;
    }

    /**
     * Cluster-center tx from tag ids and their tx (AutoPath, from Robot.clusterTagIds/clusterTagTx).
     * Every CELL's ids start a multiple of 4 above Robot.RED_TAG_MIN (30, 34, 38, 42), so the row
     * position is (id - 30) % 4. NaN with fewer than 2 distinct tags of one cluster.
     */
    public static double clusterCenterTx(int[] ids, double[] tx) {
        if (ids == null || tx == null) return Double.NaN;
        int n = Math.min(ids.length, tx.length), used = 0, cluster = -1;
        double[] fractions = new double[n], txs = new double[n];
        for (int i = 0; i < n; i++) {
            int offset = ids[i] - Robot.RED_TAG_MIN;
            if (offset < 0 || !Double.isFinite(tx[i])) continue;
            if (cluster < 0) cluster = offset / 4;
            else if (offset / 4 != cluster) continue;
            fractions[used] = CLUSTER_ROW_FRACTION[offset % 4];
            txs[used] = tx[i];
            used++;
        }
        return clusterCenterTx(fractions, txs, used);
    }

    public static Cell cellOf(int id, Robot.Alliance alliance) {
        int base = firstId(alliance);
        if (id >= base && id <= base + 3) return Cell.LOW_IDS;
        if (id >= base + 4 && id <= base + 7) return Cell.HIGH_IDS;
        return Cell.NONE;
    }

    public static String label(Cell cell, Robot.Alliance alliance) {
        int base = firstId(alliance);
        switch (cell) {
            case LOW_IDS: return "tags " + base + "-" + (base + 3);
            case HIGH_IDS: return "tags " + (base + 4) + "-" + (base + 7);
            default: return "none";
        }
    }

    /** Forget the previous choice, e.g. when the alliance changes. */
    public void reset() {
        lastChoice = Cell.NONE;
        clearResult();
    }

    private void clearResult() {
        cell = Cell.NONE;
        txDeg = Double.NaN;
        centerTxDeg = Double.NaN;
        distanceM = Double.NaN;
        distanceTagId = -1;
        tagsUsed = lowCount = highCount = 0;
        lowTyDeg = highTyDeg = Double.NaN;
        bothCellsVisible = false;
    }

    /** tags may be null or empty; tags from the other alliance or with a non-finite tx are ignored. */
    public void update(List<Tag> tags, Robot.Alliance alliance) {
        clearResult();
        if (tags == null || tags.isEmpty()) return;

        double lowTy = 0, highTy = 0;
        for (Tag tag : tags) {
            if (tag == null || !Double.isFinite(tag.txDeg)) continue;
            Cell c = cellOf(tag.id, alliance);
            double ty = Double.isFinite(tag.tyDeg) ? tag.tyDeg : 0;
            if (c == Cell.LOW_IDS) { lowCount++; lowTy += ty; }
            else if (c == Cell.HIGH_IDS) { highCount++; highTy += ty; }
        }
        if (lowCount > 0) lowTyDeg = lowTy / lowCount;
        if (highCount > 0) highTyDeg = highTy / highCount;
        bothCellsVisible = lowCount > 0 && highCount > 0;

        Cell choice;
        if (lowCount == 0 && highCount == 0) {
            return;
        } else if (!bothCellsVisible) {
            choice = lowCount > 0 ? Cell.LOW_IDS : Cell.HIGH_IDS;
        } else {
            double lowHeight = UP_CELL_TY_SIGN * lowTyDeg;
            double highHeight = UP_CELL_TY_SIGN * highTyDeg;
            if (lastChoice == Cell.LOW_IDS) {
                choice = highHeight > lowHeight + CELL_SWITCH_TY_MARGIN_DEG ? Cell.HIGH_IDS : Cell.LOW_IDS;
            } else if (lastChoice == Cell.HIGH_IDS) {
                choice = lowHeight > highHeight + CELL_SWITCH_TY_MARGIN_DEG ? Cell.LOW_IDS : Cell.HIGH_IDS;
            } else {
                choice = highHeight > lowHeight ? Cell.HIGH_IDS : Cell.LOW_IDS;
            }
        }

        double txSum = 0;
        int clusterBase = firstId(alliance) + (choice == Cell.HIGH_IDS ? 4 : 0);
        double[] fractions = new double[tags.size()], txs = new double[tags.size()];
        for (Tag tag : tags) {
            if (tag == null || !Double.isFinite(tag.txDeg) || cellOf(tag.id, alliance) != choice) continue;
            fractions[tagsUsed] = CLUSTER_ROW_FRACTION[tag.id - clusterBase];
            txs[tagsUsed] = tag.txDeg;
            txSum += tag.txDeg;
            tagsUsed++;
            // Nearest tag of the chosen CELL, matching how the distance table was measured.
            if (Double.isFinite(tag.distanceM) && tag.distanceM > 0
                    && (!Double.isFinite(distanceM) || tag.distanceM < distanceM)) {
                distanceM = tag.distanceM;
                distanceTagId = tag.id;
            }
        }
        cell = choice;
        lastChoice = choice;
        txDeg = txSum / tagsUsed;
        centerTxDeg = clusterCenterTx(fractions, txs, tagsUsed);
    }
}
