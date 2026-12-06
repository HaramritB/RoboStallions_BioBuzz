package org.firstinspires.ftc.teamcode.v2;

/**
 * Stops the feed when a ball jams in the flywheel (TeleOp V2 shot logs 2026-12-05).
 *
 * In 3 of 47 logged volleys the flywheel went from ~3100 RPM to 0-1600 RPM in about 0.4 s, just after
 * the feed started, while the intake (1.0) and transmission (0.7) kept pushing. A normal ball takes
 * at most ~15% off the flywheel; these balls wedged. With the flywheel, intake and transmission all
 * stalled, the battery fell to 6.6 V, which is when the LED went dark, and the volley was lost.
 *
 * While shooting with the gate open: if the flywheel falls below JAM_FRACTION of target while feeding,
 * the intake stops and the transmission backs off outward briefly (releases the wedged ball), then
 * holds until the flywheel is back above RESUME_FRACTION of target, and feeding resumes.
 */
public final class FeedJamGuardV2 {
    public static boolean ENABLED = true;
    /** Flywheel below this fraction of target while feeding = jam. Normal balls bottom out at ~0.85. */
    public static double JAM_FRACTION = 0.70;
    /** Feeding resumes once the flywheel is back above this fraction of target. */
    public static double RESUME_FRACTION = 0.92;
    /** Transmission backs off outward this long, at this power, when a jam is seen. */
    public static double BACKOFF_MS = 150;
    public static double BACKOFF_POWER = 0.5;

    public boolean jammed;
    public int jams;
    private double jamStartMs = Double.NaN;

    /**
     * @param active  shooting with the gate open
     * @param feeding the transmission is being commanded inward through the gate this loop
     */
    public void update(double nowMs, boolean active, boolean feeding, double rpm, double targetRpm) {
        if (!ENABLED || !active || !(targetRpm > 0) || !Double.isFinite(rpm)) {
            jammed = false;
            return;
        }
        if (!jammed && feeding && rpm < JAM_FRACTION * targetRpm) {
            jammed = true;
            jamStartMs = nowMs;
            jams++;
        } else if (jammed && nowMs - jamStartMs >= BACKOFF_MS && rpm >= RESUME_FRACTION * targetRpm) {
            jammed = false;
        }
    }

    public double intake(double intakePower) {
        return jammed ? 0 : intakePower;
    }

    public double transmission(double transmissionPower, double nowMs) {
        if (!jammed) return transmissionPower;
        // Outward is the opposite sign of the inward feed.
        return nowMs - jamStartMs < BACKOFF_MS
                ? -Math.signum(ShotSequencerV2.INWARD_TRANSMISSION) * BACKOFF_POWER : 0;
    }
}
