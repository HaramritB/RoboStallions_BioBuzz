package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Dual-motor shooter bring-up (2026-12-17). Run this FIRST after wiring the second motor, before
 * any TeleOp or Auto. Only the flywheel moves (no drive, gate or feed). Gamepad 1:
 *
 * <ul>
 *   <li>Hold X: "shooter" ALONE at low power. The flywheel must spin the SHOOTING way.</li>
 *   <li>Hold B: "shooter2" ALONE at low power. Telemetry says whether it turns the flywheel the same
 *       way as "shooter" (read from the primary encoder) - if not, flip Robot.SHOOTER2_DIRECTION.</li>
 *   <li>A: feedforward sweep, both motors, five open-loop powers, ~15 s. Fits kS and F (copy them to
 *       Robot.java). A again aborts.</li>
 *   <li>Y: spin-up test from rest at full power: time to 1000 / 2000 / 3000 RPM. Compare one vs two
 *       motors, or gear ratios, with this number.</li>
 * </ul>
 * Results are appended to /sdcard/FIRST/java/src/Datalogs/shooter_characterization.csv.
 */
@TeleOp(name = "Shooter Motor Check", group = "Testing")
public class ShooterMotorCheck extends OpMode {

    static final double CHECK_POWER = 0.20;
    static final double[] SWEEP_POWERS = {0.35, 0.42, 0.49, 0.56, 0.63};
    static final double STEP_MS = 3000, AVERAGE_MS = 1000;
    static final double SPINUP_TARGET_RPM = 3000, SPINUP_TIMEOUT_MS = 4000, AT_REST_RPM = 100;
    /** Below this speed after STALL_MS at sweep power the motors are fighting: abort. */
    static final double STALL_RPM = 200, STALL_MS = 1500;
    static final double DIRECTION_RPM = 100;

    private enum State { IDLE, SWEEP, SPINUP }

    private DcMotorEx shooter, shooter2;
    private List<LynxModule> hubs = new ArrayList<>();
    private State state = State.IDLE;
    private double stateStartMs;

    // Sweep
    private int step;
    private final double[] stepRpm = new double[SWEEP_POWERS.length];
    private final double[] stepVolts = new double[SWEEP_POWERS.length];
    private double sumRpm, sumVolts;
    private int sumCount;
    private String sweepResult = "not run (press A)";

    // Spin-up
    private final double[] spinupMarksRpm = {1000, 2000, SPINUP_TARGET_RPM};
    private final double[] spinupMs = new double[3];
    private String spinupResult = "not run (press Y with the flywheel stopped)";

    private double volts = Double.NaN;
    private String direction1 = "hold X to test", direction2 = "hold B to test";
    private String logStatus = "";

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.clearBulkCache();
        }
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.tryGet(DcMotorEx.class, Robot.SHOOTER2_NAME);
        configure(shooter, Robot.SHOOTER_DIRECTION);
        if (shooter2 != null) configure(shooter2, Robot.SHOOTER2_DIRECTION);
        if (shooter2 == null) direction2 = "no " + Robot.SHOOTER2_NAME + " in the hardware config";
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Shooter Motor Check: only the flywheel moves. Keep hands clear.");
        telemetry.addData("Motors", shooter2 != null ? "shooter + " + Robot.SHOOTER2_NAME : "shooter only");
        telemetry.addLine("Hold X: shooter alone | Hold B: shooter2 alone | A: kS/F sweep | Y: spin-up time");
        telemetry.update();
    }

    private static void configure(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = System.nanoTime() / 1e6;
        double rpm1 = shooter.getVelocity() * 60.0 / Robot.SHOOTER_TICKS_PER_REV;
        double rpm2 = shooter2 != null ? shooter2.getVelocity() * 60.0 / Robot.SHOOTER_TICKS_PER_REV : Double.NaN;
        double rpm = Robot.combinedShooterRpm(rpm1, rpm2);
        volts = readVolts();

        if (gamepad1.aWasPressed()) {
            if (state == State.SWEEP) finish("sweep aborted");
            else if (state == State.IDLE) startSweep(now);
        }
        if (gamepad1.yWasPressed() && state == State.IDLE) {
            if (Math.abs(rpm) > AT_REST_RPM) spinupResult = "wait for the flywheel to stop, then press Y";
            else {
                state = State.SPINUP;
                stateStartMs = now;
                for (int i = 0; i < spinupMs.length; i++) spinupMs[i] = Double.NaN;
            }
        }

        switch (state) {
            case SWEEP: runSweep(now, rpm); break;
            case SPINUP: runSpinup(now, rpm); break;
            default: runDirectionCheck(rpm1, rpm2); break;
        }

        telemetry.addData("Speed", "shooter %.0f | %s %s | used %.0f RPM", rpm1, Robot.SHOOTER2_NAME,
                Double.isFinite(rpm2) ? String.format(Locale.US, "%.0f", rpm2) : "--", rpm);
        telemetry.addData("Battery", "%.2f V", volts);
        telemetry.addData("State", state);
        telemetry.addData("shooter direction (X)", direction1);
        telemetry.addData("shooter2 direction (B)", direction2);
        telemetry.addData("Sweep (A)", sweepResult);
        telemetry.addData("Spin-up (Y)", spinupResult);
        if (!logStatus.isEmpty()) telemetry.addData("Log", logStatus);
        telemetry.addLine("Hold X: shooter alone | Hold B: shooter2 alone | A: kS/F sweep | Y: spin-up time");
    }

    private void runDirectionCheck(double rpm1, double rpm2) {
        boolean x = gamepad1.x, b = gamepad1.b && shooter2 != null;
        shooter.setPower(x && !b ? CHECK_POWER : 0);
        if (shooter2 != null) shooter2.setPower(b && !x ? CHECK_POWER : 0);
        if (x && !b && Math.abs(rpm1) > DIRECTION_RPM) {
            direction1 = "LOOK: is the flywheel spinning the SHOOTING way? If not, flip SHOOTER_DIRECTION and SHOOTER2_DIRECTION";
            if (shooter2 != null) {
                if (Math.abs(rpm2) < 20) direction2 = "(shooter2 encoder reads 0: not plugged in - fine, primary encoder is used)";
                else if (Math.signum(rpm2) != Math.signum(rpm1)) direction2 = "WRONG: shooter2 encoder runs backward. Flip Robot.SHOOTER2_DIRECTION";
            }
        }
        if (b && !x && Math.abs(rpm1) > DIRECTION_RPM) {
            direction2 = rpm1 > 0 ? "OK: shooter2 turns the flywheel the same way as shooter"
                    : "WRONG: shooter2 turns the flywheel BACKWARD. Flip Robot.SHOOTER2_DIRECTION";
        }
    }

    private void startSweep(double now) {
        state = State.SWEEP;
        step = 0;
        stateStartMs = now;
        sumRpm = sumVolts = 0;
        sumCount = 0;
        sweepResult = "running step 1";
    }

    private void runSweep(double now, double rpm) {
        double elapsed = now - stateStartMs;
        double power = SWEEP_POWERS[step];
        setBoth(power);
        if (step == 0 && elapsed >= STALL_MS && rpm < STALL_RPM) {
            finish("ABORTED: flywheel not turning at " + power + " power. Motors fighting? Check directions (X / B).");
            return;
        }
        if (elapsed >= STEP_MS - AVERAGE_MS && Double.isFinite(rpm)) {
            sumRpm += rpm;
            if (Double.isFinite(volts)) sumVolts += volts;
            sumCount++;
        }
        sweepResult = String.format(Locale.US, "step %d/%d: power %.2f, %.0f RPM", step + 1, SWEEP_POWERS.length, power, rpm);
        if (elapsed < STEP_MS) return;
        stepRpm[step] = sumCount > 0 ? sumRpm / sumCount : Double.NaN;
        stepVolts[step] = sumCount > 0 && sumVolts > 0 ? sumVolts / sumCount : Double.NaN;
        sumRpm = sumVolts = 0;
        sumCount = 0;
        step++;
        stateStartMs = now;
        if (step < SWEEP_POWERS.length) return;

        double[] fit = FlywheelController.fitFeedforward(SWEEP_POWERS, stepRpm, stepVolts);
        if (fit == null) {
            finish("fit failed: not enough steady readings");
            return;
        }
        double fOnly = FlywheelController.fOnlyAt(fit[0], fit[1], 3200);
        finish(String.format(Locale.US, "kS=%.4f F=%.4f (r2 %.4f). Robot.java: SHOOTER_KS=%.4f, SHOOTER_F and "
                        + "V2_TELEOP_SHOOTER_F=%.4f. Or keep kS 0 and use F=%.4f (exact at 3200 RPM)",
                fit[0], fit[1], fit[2], fit[0], fit[1], fOnly));
        appendLog(fit, fOnly);
    }

    private void runSpinup(double now, double rpm) {
        double elapsed = now - stateStartMs;
        for (int i = 0; i < spinupMarksRpm.length; i++) {
            if (Double.isNaN(spinupMs[i]) && rpm >= spinupMarksRpm[i]) spinupMs[i] = elapsed;
        }
        if (Double.isFinite(spinupMs[spinupMs.length - 1])) {
            finishSpinup(String.format(Locale.US, "full power from rest: 1000 RPM %.0f ms, 2000 RPM %.0f ms, 3000 RPM %.0f ms (%.2f V)",
                    spinupMs[0], spinupMs[1], spinupMs[2], volts));
            return;
        }
        if (elapsed >= SPINUP_TIMEOUT_MS || (elapsed >= STALL_MS && rpm < STALL_RPM)) {
            finishSpinup(String.format(Locale.US, "did not reach %.0f RPM (%.0f after %.0f ms) - motors fighting or too slow a gear?",
                    SPINUP_TARGET_RPM, rpm, elapsed));
            return;
        }
        setBoth(1.0);
    }

    private void finishSpinup(String result) {
        spinupResult = result;
        setBoth(0);
        state = State.IDLE;
    }

    private void finish(String result) {
        sweepResult = result;
        setBoth(0);
        state = State.IDLE;
    }

    private void setBoth(double power) {
        shooter.setPower(power);
        if (shooter2 != null) shooter2.setPower(power);
    }

    private double readVolts() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0) lowest = Math.min(lowest, v);
        }
        return Double.isInfinite(lowest) ? Double.NaN : lowest;
    }

    private void appendLog(double[] fit, double fOnly) {
        try {
            File folder = new File(AppUtil.FIRST_FOLDER, FlywheelTuning.DATALOG_SUBFOLDER);
            if (!folder.exists() && !folder.mkdirs()) throw new IOException("cannot create " + folder);
            File file = new File(folder, "shooter_characterization.csv");
            boolean header = !file.exists();
            try (FileWriter out = new FileWriter(file, true)) {
                if (header) out.write("time_ms,motors,kS,F,r2,F_only_3200,powers,rpms,volts\n");
                StringBuilder rpms = new StringBuilder(), vs = new StringBuilder(), ps = new StringBuilder();
                for (int i = 0; i < SWEEP_POWERS.length; i++) {
                    String sep = i == 0 ? "" : " ";
                    ps.append(sep).append(SWEEP_POWERS[i]);
                    rpms.append(sep).append(String.format(Locale.US, "%.0f", stepRpm[i]));
                    vs.append(sep).append(String.format(Locale.US, "%.2f", stepVolts[i]));
                }
                out.write(String.format(Locale.US, "%d,%d,%.5f,%.4f,%.5f,%.4f,%s,%s,%s%n", System.currentTimeMillis(),
                        shooter2 != null ? 2 : 1, fit[0], fit[1], fit[2], fOnly, ps, rpms, vs));
            }
            logStatus = "saved to " + file.getAbsolutePath();
        } catch (IOException | RuntimeException e) {
            logStatus = "not saved: " + e;
        }
    }

    @Override
    public void stop() {
        setBoth(0);
    }
}
