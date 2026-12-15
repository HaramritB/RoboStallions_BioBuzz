package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Finds the flower-ramp endpoints for the two mirrored servos (flowerLeft, flowerRight). Nothing
 * moves during INIT; on START both servos go to 0.5 (the horn-mounting center). Jogging moves the
 * left servo's command and the right servo always gets 1 - that, so they turn opposite ways.
 */
@TeleOp(name = "Flower Calibration", group = "Test")
public class FlowerCalibration extends LinearOpMode {
    public static final String PREFERENCES = "biobuzz_flower_calibration_v1";
    private static final double NORMAL_STEP = 0.05;
    private static final double FINE_STEP = 0.005;
    private Servo left, right;
    private SharedPreferences preferences;
    private double command = Double.NaN;
    private double markedOn = Double.NaN;
    private double markedOff = Double.NaN;
    private double savedOn = Double.NaN;
    private double savedOff = Double.NaN;
    private String status = "PWM OFF. Free the linkage before the first reference command.";

    @Override
    public void runOpMode() {
        left = hardwareMap.tryGet(Servo.class, FlowerLever.LEFT_NAME);
        if (left == null) left = hardwareMap.tryGet(Servo.class, FlowerLever.LEGACY_NAME);
        right = hardwareMap.tryGet(Servo.class, FlowerLever.RIGHT_NAME);
        if (left == null && right == null) {
            telemetry.addLine("Configure \"" + FlowerLever.LEFT_NAME + "\" and \"" + FlowerLever.RIGHT_NAME
                    + "\" as Servo on REV hub servo ports.");
            telemetry.addLine("No position was commanded.");
            telemetry.update();
            waitForStart();
            return;
        }
        release();
        preferences = hardwareMap.appContext.getSharedPreferences(PREFERENCES, Context.MODE_PRIVATE);
        savedOn = preferences.getFloat("on", Float.NaN);
        savedOff = preferences.getFloat("off", Float.NaN);
        telemetry.setMsTransmissionInterval(100);

        try {
            while (opModeInInit()) {
                show();
                telemetry.update();
                idle();
            }
            if (opModeIsActive()) {
                move(FlowerLever.CENTER_POSITION);
                status = "Both servos at 0.5 (center). Mount the horns here, then jog to find ON/OFF.";
            }
            while (opModeIsActive()) {
                boolean a = gamepad1.aWasPressed();
                boolean b = gamepad1.b;
                boolean x = gamepad1.xWasPressed();
                boolean y = gamepad1.yWasPressed();
                boolean left = gamepad1.dpadLeftWasPressed();
                boolean right = gamepad1.dpadRightWasPressed();
                boolean on = gamepad1.dpadUpWasPressed();
                boolean off = gamepad1.dpadDownWasPressed();

                if (b) {
                    release();
                    status = "PWM OFF. Command reference again before jogging or recalling.";
                } else if (a && gamepad1.left_bumper && !gamepad1.right_bumper) {
                    move(0.5);
                    status = "Both servos at 0.5 (center). Mount the horns here.";
                } else if (gamepad1.right_bumper && (left != right)) {
                    if (Double.isFinite(command)) {
                        double step = gamepad1.left_bumper ? FINE_STEP : NORMAL_STEP;
                        move(command + (right ? step : -step));
                        status = "Jogged one step. B releases PWM.";
                    } else {
                        status = "No powered reference. Free linkage, then LB+A.";
                    }
                } else if (gamepad1.right_bumper && (on != off)) {
                    if (Double.isFinite(command) && validPair(savedOn, savedOff)) {
                        move(on ? savedOn : savedOff);
                        status = on ? "Recalled saved ON." : "Recalled saved OFF.";
                    } else {
                        status = "Recall needs a powered reference and a saved ON/OFF pair.";
                    }
                } else if (x != y) {
                    if (Double.isFinite(command)) {
                        if (x) markedOn = command;
                        else markedOff = command;
                        status = x ? "ON marked; mark OFF then A to save both."
                                : "OFF marked; mark ON then A to save both.";
                    } else {
                        status = "No powered reference to mark.";
                    }
                } else if (a && !gamepad1.left_bumper && !gamepad1.right_bumper) {
                    if (!validPair(markedOn, markedOff)) {
                        status = "Mark two distinct positions with X (ON) and Y (OFF) first.";
                    } else if (preferences.edit().putFloat("on", (float) markedOn)
                            .putFloat("off", (float) markedOff).commit()) {
                        savedOn = markedOn;
                        savedOff = markedOff;
                        status = "ON and OFF saved on this Robot Controller.";
                    } else {
                        status = "SAVE FAILED. Record the marked values and retry A.";
                    }
                }
                holdPosition();
                show();
                telemetry.update();
                idle();
            }
        } finally {
            release();
        }
    }

    private void move(double position) {
        command = Math.max(0, Math.min(1, position));
        FlowerLever.command(left, command);
        FlowerLever.command(right, FlowerLever.mirrored(command));
    }

    private void release() {
        if (left instanceof PwmControl) ((PwmControl) left).setPwmDisable();
        if (right instanceof PwmControl) ((PwmControl) right).setPwmDisable();
        command = Double.NaN;
    }

    private static boolean pwmOn(Servo s) {
        return s != null && (!(s instanceof PwmControl) || ((PwmControl) s).isPwmEnabled());
    }

    private void holdPosition() {
        // Servo PWM normally persists between commands. Restore it if it was disabled
        // while a hold is requested; releasing invalidates command so B stays released.
        if (Double.isFinite(command) && ((left != null && !pwmOn(left)) || (right != null && !pwmOn(right)))) {
            move(command);
        }
    }

    static boolean validPair(double on, double off) {
        return Double.isFinite(on) && Double.isFinite(off)
                && on >= 0 && on <= 1 && off >= 0 && off <= 1
                && Math.abs(on - off) >= 0.0001;
    }

    private void show() {
        telemetry.addLine("FLOWER CALIBRATION - GAMEPAD 1 (two mirrored servos)");
        telemetry.addData("Status", status);
        telemetry.addLine("START / LB+A: both servos to 0.5 (center) to mount the horns.");
        telemetry.addLine("Values below are the LEFT servo; the right always gets 1 - left.");
        telemetry.addLine("RB + D-pad left/right: -/+0.05 per press; add LB for 0.005.");
        telemetry.addLine("X: mark ON; Y: mark OFF; A: save BOTH; B: release PWM.");
        telemetry.addLine("RB + D-pad up/down: recall saved ON/OFF after establishing reference.");
        telemetry.addData("Current command", Double.isFinite(command)
                ? String.format(java.util.Locale.US, "left %.4f / right %.4f", command, FlowerLever.mirrored(command))
                : "unknown / PWM off");
        telemetry.addData("Marked (not yet saved)", "ON=%.4f OFF=%.4f", markedOn, markedOff);
        telemetry.addData("Saved endpoints", validPair(savedOn, savedOff)
                ? String.format(java.util.Locale.US, "ON=%.4f OFF=%.4f", savedOn, savedOff) : "none");
        telemetry.addData("TeleOp / Auto endpoints", "ON left %.4f / right %.4f, OFF left %.4f / right %.4f",
                FlowerLever.DEPLOYED_POSITION, FlowerLever.RIGHT_DEPLOYED_POSITION,
                FlowerLever.RETRACTED_POSITION, FlowerLever.RIGHT_RETRACTED_POSITION);
        telemetry.addData("Left servo", left == null ? "MISSING: configure " + FlowerLever.LEFT_NAME
                : "port " + left.getPortNumber() + "; " + left.getConnectionInfo());
        telemetry.addData("Right servo", right == null ? "MISSING: configure " + FlowerLever.RIGHT_NAME
                : "port " + right.getPortNumber() + "; " + right.getConnectionInfo());
        telemetry.addData("Position hold", Double.isFinite(command) ? "ACTIVE until B or STOP" : "RELEASED");
        telemetry.addData("PWM signal", "left %s / right %s", left == null ? "-" : pwmOn(left) ? "ENABLED" : "DISABLED",
                right == null ? "-" : pwmOn(right) ? "ENABLED" : "DISABLED");
        telemetry.addLine("PWM status does not measure servo supply voltage or current.");
        telemetry.addLine("Command values are not measured shaft angles. STOP releases PWM.");
    }
}
