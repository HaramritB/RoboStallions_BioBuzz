package org.firstinspires.ftc.teamcode.v2;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.CameraPoseCorrector;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.util.Locale;

/**
 * TeleOp V2 camera diagnostics (2026-11-28): one CSV row per fresh Limelight frame of our HIVE with
 * the raw and corrected pose, turret angle, each tag's tx, and what the drift filter did. Written to
 * /sdcard/FIRST/java/src/Datalogs/camera_<millis>.csv. Used to find where a steady camera
 * correction comes from (turret zero, turret scale, CELL position, tag layout). Never stops TeleOp:
 * any file error just turns logging off.
 */
public final class CameraLogV2 {
    static final String FOLDER = "java/src/Datalogs";
    private static final long FLUSH_NS = 1_000_000_000L;

    private BufferedWriter out;
    private long startNs = -1, lastFlushNs;
    public String fileName = "not logging";
    public int rows;

    public static CameraLogV2 open() {
        CameraLogV2 log = new CameraLogV2();
        try {
            File folder = new File(AppUtil.FIRST_FOLDER, FOLDER);
            if (!folder.exists() && !folder.mkdirs()) return log;
            File file = new File(folder, "camera_" + System.currentTimeMillis() + ".csv");
            log.out = new BufferedWriter(new FileWriter(file));
            log.out.write("t_s,event,alliance,raw_x_in,raw_y_in,raw_heading_deg,x_in,y_in,heading_deg,speed_in_s,"
                    + "turret_enc_deg,turret_phys_deg,turret_dps,aim_trim_deg,cluster_id,far_cell,landmark_x_in,landmark_y_in,"
                    + "tags_used,hive_tx_deg,tag_offset_deg,distance_m,frame_age_ms,meas_bearing_deg,pred_bearing_deg,"
                    + "innovation_deg,cam_dx_in,cam_dy_in,cam_dheading_deg,fixes,rejected,tags");
            log.out.newLine();
            log.fileName = file.getName();
        } catch (Exception | LinkageError ignored) {
            log.close();
            log.fileName = "not logging";
        }
        return log;
    }

    void frame(RobotV2 v2, int clusterId, boolean far, double turretDegS, String event) {
        if (out == null) return;
        StringBuilder tags = new StringBuilder();
        for (HiveTargetV2.Tag t : v2.lastTags()) {
            if (tags.length() > 0) tags.append(' ');
            tags.append(t.id).append(':').append(String.format(Locale.US, "%.2f/%.2f", t.txDeg, t.tyDeg));
        }
        CameraPoseCorrector c = v2.camera;
        double[] lm = org.firstinspires.ftc.teamcode.FieldGeometry.tagLandmarkIn(v2.visibleClusterIds(), far);
        if (lm == null) lm = new double[]{Double.NaN, Double.NaN};
        write(String.format(Locale.US,
                "%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.1f,%.2f,%d,%d,%.2f,%.2f,%d,%.2f,%.2f,%.3f,%.0f,"
                        + "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%s",
                event, v2.robot.alliance, v2.rawXIn, v2.rawYIn, Math.toDegrees(v2.rawHeadingRad), v2.xIn, v2.yIn,
                Math.toDegrees(v2.headingRad), v2.rawSpeedInS, v2.robot.turretDegrees(), v2.turretPhysicalDeg(),
                turretDegS, v2.aim.aimTrimDeg, clusterId, far ? 1 : 0, lm[0], lm[1],
                v2.hive.tagsUsed, v2.hive.txDeg, v2.lastTagOffsetDeg, v2.hive.distanceM, v2.frameAgeMs,
                c.lastMeasuredDeg, c.lastPredictedDeg, c.lastInnovationDeg, c.dxIn(), c.dyIn(), c.dHeadingDeg(),
                c.fixes, c.rejected, tags));
    }

    void event(String event, RobotV2 v2) {
        if (out == null) return;
        write(String.format(Locale.US, "%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,,,,,,,,,,,,,,,,,,%.2f,%.2f,%.2f,%d,%d,",
                event, v2.robot.alliance, v2.rawXIn, v2.rawYIn, Math.toDegrees(v2.rawHeadingRad), v2.xIn, v2.yIn,
                Math.toDegrees(v2.headingRad), v2.camera.dxIn(), v2.camera.dyIn(), v2.camera.dHeadingDeg(),
                v2.camera.fixes, v2.camera.rejected));
    }

    private void write(String values) {
        try {
            long now = System.nanoTime();
            if (startNs < 0) { startNs = now; lastFlushNs = now; }
            out.write(String.format(Locale.US, "%.3f,", (now - startNs) / 1e9));
            out.write(values);
            out.newLine();
            rows++;
            if (now - lastFlushNs >= FLUSH_NS) { out.flush(); lastFlushNs = now; } // Survives STOP.
        } catch (Exception ignored) {
            close();
        }
    }

    public void close() {
        if (out == null) return;
        try { out.close(); } catch (Exception ignored) { }
        out = null;
    }
}
