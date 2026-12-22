package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

/**
 * Software flywheel speed controller for the dual-motor shooter (2026-12-17).
 *
 * <p>Why software and not the hub's velocity PIDF: the hub runs a separate PIDF for each motor
 * from that motor's own encoder. With two motors on one flywheel the two loops would fight (and a
 * motor whose encoder is not plugged in would sit at full power forever). This class computes ONE
 * power from one speed reading and Robot sends it to both motors, so they always share the load.
 *
 * <p>Gains stay in the hub's units (P and F as passed to setVelocityPIDFCoefficients), so the
 * team's tuned numbers (P 320, F 11.96) carry over: power = (F * target ticks/s + P * error
 * ticks/s) / 32767. kS is an extra constant power for friction (0 until characterized).
 *
 * <p>Modes (Flywheel Tuning cycles them with START so they can be compared on the same battery):
 * <ul>
 *   <li>HYBRID (default): bang-bang recovery plus feedforward. Full power while the flywheel is
 *       well below target (FEED_BOOST_ENTER_RPM, held until within FEED_BOOST_EXIT_RPM, acting on
 *       the predicted speed while accelerating so it does not overshoot), then feedforward + P to
 *       hold. This is what top teams call a "fusion" / "bang-bang + FF" controller.</li>
 *   <li>PIDF: feedforward + P only, the law the hub ran (for comparison).</li>
 *   <li>BANG_BANG: full power below target - BANG_BANG_BAND_RPM, zero above target +
 *       BANG_BANG_BAND_RPM, feedforward in between.</li>
 * </ul>
 *
 * <p>Stall guard: if the motors get at least STALL_MIN_POWER for STALL_MS and the flywheel is still
 * below STALL_MAX_RPM, output is cut to 0 until the shooter is switched off and on again. That is
 * what a reversed second motor (the two motors fighting) or an unplugged encoder looks like.
 */
public final class FlywheelController {

    public enum Mode {
        HYBRID, PIDF, BANG_BANG;

        public Mode next() {
            Mode[] all = values();
            return all[(ordinal() + 1) % all.length];
        }
    }

    /** Mode every OpMode starts in. */
    public static Mode DEFAULT_MODE = Mode.HYBRID;
    /** BANG_BANG mode: full power below target minus this, zero above target plus this, RPM. */
    public static double BANG_BANG_BAND_RPM = 30;

    /** Stall guard: power at or above this... */
    public static double STALL_MIN_POWER = 0.5;
    /** ...for this long... */
    public static double STALL_MS = 1500;
    /** ...with the flywheel still below this speed (RPM) cuts the output. Real spin-up passes it in ~0.2 s. */
    public static double STALL_MAX_RPM = 300;

    /** Hub velocity PIDF output scale: 32767 = full power. */
    static final double HUB_FULL_SCALE = 32767.0;
    static final double TICKS_PER_RPM = Robot.SHOOTER_TICKS_PER_REV / 60.0;

    // ---- state, readable for telemetry and logs
    public Mode mode = DEFAULT_MODE;
    /** Last commanded speed, RPM (0 after reset). */
    public double targetRpm;
    /** Full-power recovery is on (HYBRID boost, or BANG_BANG below its band). */
    public boolean boosting;
    /** Last output power (0..1), sent to both motors. */
    public double power;
    /** Flywheel acceleration, RPM/s (over at least Robot.FEED_SLOPE_WINDOW_MS). */
    public double slopeRpmS;
    /** Error the controller acted on (predicted while accelerating in HYBRID). */
    public double controlErrorRpm;
    /** The feedforward part of the last output (kS + F * target), power. */
    public double feedforwardPower;
    /** Stall guard tripped: output held at 0 until reset() (shooter off). */
    public boolean stalled;

    private double stallStartMs = Double.NaN;
    private final double[] sampleT = new double[16], sampleRpm = new double[16];
    private int samples, next;

    /** Shooter off: clear boost, the slope history and a tripped stall guard. */
    public void reset() {
        boosting = false;
        power = 0;
        targetRpm = 0;
        slopeRpmS = 0;
        controlErrorRpm = 0;
        feedforwardPower = 0;
        stalled = false;
        stallStartMs = Double.NaN;
        samples = 0;
    }

    /**
     * One control step. Gains are the voltage-compensated values (Robot.compensatedShooterF).
     *
     * @param nowMs     monotonic time, ms
     * @param targetRpm commanded speed
     * @param measuredRpm flywheel speed (Robot.shooterRpm(): both encoders averaged when they agree)
     * @param p         P in hub units
     * @param f         F in hub units, already voltage-compensated
     * @param kS        static-friction power, already voltage-compensated
     * @return power for both motors, 0..1
     */
    public double update(double nowMs, double targetRpm, double measuredRpm, double p, double f, double kS) {
        if (!Double.isFinite(targetRpm) || targetRpm <= 0) {
            reset();
            return 0;
        }
        this.targetRpm = targetRpm;
        double error = targetRpm - measuredRpm;
        if (!Double.isFinite(error)) error = 0;
        slopeRpmS = recordSample(nowMs, measuredRpm);
        feedforwardPower = feedforward(targetRpm, f, kS);

        double out;
        switch (mode) {
            case PIDF:
                boosting = false;
                controlErrorRpm = error;
                out = feedforwardPower + p * error * TICKS_PER_RPM / HUB_FULL_SCALE;
                break;
            case BANG_BANG:
                controlErrorRpm = Robot.feedControlError(error, slopeRpmS);
                boosting = controlErrorRpm > BANG_BANG_BAND_RPM;
                out = boosting ? 1.0 : controlErrorRpm < -BANG_BANG_BAND_RPM ? 0.0 : feedforwardPower;
                break;
            case HYBRID:
            default:
                controlErrorRpm = Robot.feedControlError(error, slopeRpmS);
                if (!Robot.FEED_BOOST_ENABLED) boosting = false;
                else if (!boosting && controlErrorRpm > Robot.FEED_BOOST_ENTER_RPM) boosting = true;
                else if (boosting && controlErrorRpm < Robot.FEED_BOOST_EXIT_RPM) boosting = false;
                out = boosting ? 1.0 : feedforwardPower + p * controlErrorRpm * TICKS_PER_RPM / HUB_FULL_SCALE;
                break;
        }
        out = Range.clip(Double.isFinite(out) ? out : 0, 0, 1);

        if (out >= STALL_MIN_POWER && !(measuredRpm >= STALL_MAX_RPM)) {
            if (Double.isNaN(stallStartMs)) stallStartMs = nowMs;
            else if (nowMs - stallStartMs >= STALL_MS) stalled = true;
        } else {
            stallStartMs = Double.NaN;
        }
        if (stalled) {
            boosting = false;
            out = 0;
        }
        power = out;
        return out;
    }

    /** kS + F * target, as power (0 for no target). */
    public static double feedforward(double targetRpm, double f, double kS) {
        if (!Double.isFinite(targetRpm) || targetRpm <= 0) return 0;
        return kS + f * targetRpm * TICKS_PER_RPM / HUB_FULL_SCALE;
    }

    /** Stores one reading; returns RPM/s against the newest reading at least FEED_SLOPE_WINDOW_MS old (else 0). */
    private double recordSample(double nowMs, double rpm) {
        double slope = 0;
        for (int age = 0; age < samples; age++) {
            int i = ((next - 1 - age) % sampleT.length + sampleT.length) % sampleT.length;
            double dt = nowMs - sampleT[i];
            if (dt >= Robot.FEED_SLOPE_WINDOW_MS) {
                slope = (rpm - sampleRpm[i]) / (dt / 1000.0);
                break;
            }
        }
        sampleT[next] = nowMs;
        sampleRpm[next] = rpm;
        next = (next + 1) % sampleT.length;
        samples = Math.min(samples + 1, sampleT.length);
        return Double.isFinite(slope) ? slope : 0;
    }

    // ================================================================ characterization fit

    /** F that gives the same feedforward power at {@code rpm} with kS = 0. */
    public static double fOnlyAt(double kS, double f, double rpm) {
        return f + kS * HUB_FULL_SCALE / (rpm * TICKS_PER_RPM);
    }

    /**
     * Least-squares fit of power = kS + kV * rpm from steady open-loop points (Shooter Motor Check),
     * each power first normalized to Robot.SHOOTER_F_REFERENCE_VOLTS. Returns
     * {kS, F (hub units at the reference voltage), r squared}, or null with fewer than 2 usable points.
     */
    public static double[] fitFeedforward(double[] power, double[] rpm, double[] volts) {
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (int i = 0; i < power.length; i++) {
            double v = volts[i];
            double y = power[i] * (Double.isFinite(v) && v > 0 ? v / Robot.SHOOTER_F_REFERENCE_VOLTS : 1.0);
            double x = rpm[i];
            if (!Double.isFinite(x) || !Double.isFinite(y) || x <= 0) continue;
            n++;
            sx += x; sy += y; sxx += x * x; sxy += x * y; syy += y * y;
        }
        if (n < 2) return null;
        double denominator = n * sxx - sx * sx;
        if (denominator <= 0) return null;
        double kV = (n * sxy - sx * sy) / denominator;
        double kS = (sy - kV * sx) / n;
        double ssTot = syy - sy * sy / n;
        double ssRes = 0;
        for (int i = 0; i < power.length; i++) {
            double v = volts[i];
            double y = power[i] * (Double.isFinite(v) && v > 0 ? v / Robot.SHOOTER_F_REFERENCE_VOLTS : 1.0);
            double x = rpm[i];
            if (!Double.isFinite(x) || !Double.isFinite(y) || x <= 0) continue;
            double r = y - (kS + kV * x);
            ssRes += r * r;
        }
        double r2 = ssTot > 0 ? 1 - ssRes / ssTot : 1;
        return new double[]{kS, kV * HUB_FULL_SCALE / TICKS_PER_RPM, r2};
    }
}
