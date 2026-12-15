package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.util.Locale;

/**
 * TeleOp V2 shooter trace (2026-11-28): one CSV row per loop while the flywheel is on, so a shooting
 * session shows the flywheel speed as each ball leaves, the controller mode (HUB / HOLD / BOOST),
 * the feed and the chosen RPM. Written to /sdcard/FIRST/java/src/Datalogs/shots_<millis>.csv.
 * Never stops TeleOp: any file error just turns logging off.
 */
public final class ShotTraceV2 {
    private static final long FLUSH_NS = 1_000_000_000L;

    private BufferedWriter out;
    private long startNs = -1, lastFlushNs;
    public String fileName = "not logging";
    public int rows;

    public static ShotTraceV2 open() {
        ShotTraceV2 log = new ShotTraceV2();
        try {
            File folder = new File(AppUtil.FIRST_FOLDER, CameraLogV2.FOLDER);
            if (!folder.exists() && !folder.mkdirs()) return log;
            File file = new File(folder, "shots_" + System.currentTimeMillis() + ".csv");
            log.out = new BufferedWriter(new FileWriter(file));
            log.out.write("t_s,loop_ms,shooting,phase,gate_open,rpm,commanded_rpm,base_rpm,trim_rpm,mode,shooter_power,"
                    + "battery_v,applied_f,transmission_power,shoot_feed_power,intake_power,ball_present,ball_cm,"
                    + "distance_m,distance_source,raw_tag_distance_m,tags_used,turret_phys_deg,turret_goal_deg,aimed,"
                    + "aim_trim_deg,x_in,y_in,heading_deg,rpm_slope,aim_state,center_tx_deg,jam,"
                    + "shooter_a,intake_a,transmission_a");
            log.out.newLine();
            log.fileName = file.getName();
        } catch (Exception | LinkageError ignored) {
            log.close();
            log.fileName = "not logging";
        }
        return log;
    }

    /** Call once per loop after the shooter, gate and feed commands are set. Logs only with the flywheel on. */
    void loop(RobotV2 v2, boolean shooting, ShotSequencerV2 sequencer, double transmissionPower,
              double shootFeedPower, double intakePower, boolean jammed) {
        Robot r = v2.robot;
        if (out == null || !r.shooterOn) return;
        readOneCurrent(r, sequencer.gateOpen);
        String mode = r.shooterFeedBoost ? "BOOST" : r.shooterSoftwareControl ? "HOLD" : "HUB";
        write(String.format(Locale.US,
                "%.1f,%d,%s,%d,%.0f,%.0f,%.0f,%.0f,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.1f,%.3f,%s,%.3f,%d,%.2f,%.2f,%d,"
                        + "%.1f,%.1f,%.1f,%.1f,%.0f,%s,%.2f,%d,%.2f,%.2f,%.2f",
                v2.loopMs, shooting ? 1 : 0, sequencer.phase, sequencer.gateOpen ? 1 : 0, r.shooterRpm(),
                v2.commandedRpm(), v2.baseRpm, r.rpmTrim, mode, r.shooterCommandedPower, v2.batteryVolts,
                v2.appliedF, transmissionPower, shootFeedPower, intakePower, r.ballPresent ? 1 : 0,
                r.ballDistanceCm, v2.shotDistanceM, v2.distanceFilter.source, v2.hive.distanceM, v2.hive.tagsUsed,
                v2.turretPhysicalDeg(), v2.aim.goalDeg, v2.aimed() ? 1 : 0, v2.aim.aimTrimDeg, v2.xIn, v2.yIn,
                Math.toDegrees(v2.headingRad), r.shooterRpmSlope, v2.aim.state.replace(',', ' '), v2.hive.centerTxDeg,
                jammed ? 1 : 0, amps[0], amps[1], amps[2]));
    }

    /*
     * Motor current (amps) for shooter, intake and transmission, to tell a stalled motor from a weak
     * battery. Each read is a separate hub command (~2-3 ms), so only while the gate is open, and only
     * one motor per loop in turn; the other two columns hold their last reading (NaN until read).
     */
    private final double[] amps = {Double.NaN, Double.NaN, Double.NaN};
    private int nextCurrent;

    private void readOneCurrent(Robot r, boolean gateOpen) {
        if (!gateOpen) return;
        DcMotorEx motor = nextCurrent == 0 ? r.shooter : nextCurrent == 1 ? r.intake : r.transmission;
        try {
            if (motor != null) amps[nextCurrent] = motor.getCurrent(CurrentUnit.AMPS);
        } catch (Exception ignored) {
            amps[nextCurrent] = Double.NaN;
        }
        nextCurrent = (nextCurrent + 1) % amps.length;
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
