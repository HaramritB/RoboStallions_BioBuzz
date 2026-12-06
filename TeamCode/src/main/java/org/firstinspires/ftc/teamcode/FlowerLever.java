package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Shared flower-ramp positions and PWM behavior for TeleOp and Auto.
 *
 * Since 2026-11-28 the ramp is lifted by TWO servos, one on each side, that must turn in opposite
 * directions. Each side has its own ON/OFF positions (team-calibrated 2026-12-05): OFF is an exact
 * mirror (right = 1 - left), but the right side touches the ground 0.02 before its mirrored ON
 * position, so its ON stops 0.02 short. Calibration moves ({@link #moveTo}) still use the plain
 * mirror {@code 1 - position} about the 0.5 center. Mount both servo horns with the servos at 0.5
 * (Flower Calibration does that on START) so the two sides line up.
 */
public final class FlowerLever {
    /** Driver Hub configuration names (both "Servo" on a REV hub servo port). */
    public static final String LEFT_NAME = "flowerLeft";
    public static final String RIGHT_NAME = "flowerRight";
    /** The old single-servo name, still accepted for the left servo. */
    public static final String LEGACY_NAME = "flower";

    /** LEFT servo positions (team-calibrated 2026-12-05: ON 0.41, OFF 0.785). */
    public static final double DEPLOYED_POSITION = 0.41;
    public static final double RETRACTED_POSITION = 0.785;
    /** How far before its mirrored ON position (0.59) the right side reaches the ground. */
    public static final double RIGHT_GROUND_MARGIN = 0.02;
    /** RIGHT servo positions: OFF 0.215 (mirror of the left), ON 0.57 = 0.59 - 0.02 so it stops at the
     *  ground instead of pushing into it. */
    public static final double RIGHT_DEPLOYED_POSITION = 0.57;
    public static final double RIGHT_RETRACTED_POSITION = 0.215;
    /** Where both servos are put to mount the horns / find the endpoints. */
    public static final double CENTER_POSITION = 0.5;

    private final Servo left;
    private final Servo right;
    private boolean commanded;
    private boolean deployed;

    /** Mapping the lever does not move it during INIT. */
    public FlowerLever(Servo left) { this(left, null); }

    /** {@code right} may be null (not configured); then only the left side is driven. */
    public FlowerLever(Servo left, Servo right) {
        if (left == null && right == null) throw new IllegalArgumentException("No flower servo");
        this.left = left;
        this.right = right;
    }

    /** Maps flowerLeft (or the old "flower") and flowerRight. Throws if neither is configured. */
    public static FlowerLever map(HardwareMap hw) {
        Servo l = hw.tryGet(Servo.class, LEFT_NAME);
        if (l == null) l = hw.tryGet(Servo.class, LEGACY_NAME);
        Servo r = hw.tryGet(Servo.class, RIGHT_NAME);
        if (l == null && r == null) {
            throw new IllegalArgumentException("Configure the flower ramp servos as \"" + LEFT_NAME
                    + "\" and \"" + RIGHT_NAME + "\" (Servo) on the Driver Hub");
        }
        return new FlowerLever(l, r);
    }

    /** The right servo's command for a left-servo position: opposite direction about 0.5. */
    public static double mirrored(double leftPosition) { return 1.0 - leftPosition; }

    public static double leftPosition(boolean deployed) { return deployed ? DEPLOYED_POSITION : RETRACTED_POSITION; }

    public static double rightPosition(boolean deployed) {
        return deployed ? RIGHT_DEPLOYED_POSITION : RIGHT_RETRACTED_POSITION;
    }

    /** Command one servo and make sure its PWM is on. */
    public static void command(Servo servo, double position) {
        if (servo == null) return;
        servo.setPosition(Math.max(0, Math.min(1, position)));
        if (servo instanceof PwmControl) ((PwmControl) servo).setPwmEnable();
    }

    /** Old single-servo helper (left side). */
    public static void command(Servo servo, boolean deployed) { command(servo, leftPosition(deployed)); }

    /** Put both sides at a left-servo position (the right gets the mirror). */
    public void moveTo(double leftPos) {
        command(left, leftPos);
        command(right, mirrored(leftPos));
    }

    public void setDeployed(boolean deployed) {
        commanded = true; // Also retry retraction during cleanup if this hardware write fails.
        this.deployed = deployed;
        RuntimeException failure = null;
        // Command both sides even if one write fails, so the ramp never twists.
        try { command(left, leftPosition(deployed)); } catch (RuntimeException e) { failure = e; }
        try { command(right, rightPosition(deployed)); } catch (RuntimeException e) { if (failure == null) failure = e; }
        if (failure != null) throw failure;
    }

    public boolean deployed() { return deployed; }

    /** Re-send the last command if the hub dropped either servo's PWM. */
    public void refresh() {
        if (commanded && (pwmDropped(left) || pwmDropped(right))) setDeployed(deployed);
    }

    private static boolean pwmDropped(Servo s) {
        return s instanceof PwmControl && !((PwmControl) s).isPwmEnabled();
    }

    public void stop() { if (commanded) setDeployed(false); }

    public boolean hasLeft() { return left != null; }
    public boolean hasRight() { return right != null; }

    /** Telemetry: which servos are configured. */
    public String hardwareStatus() {
        if (left != null && right != null) return "both servos (" + LEFT_NAME + ", " + RIGHT_NAME + ")";
        return left != null ? "ONLY LEFT - configure \"" + RIGHT_NAME + "\""
                : "ONLY RIGHT - configure \"" + LEFT_NAME + "\"";
    }
}
