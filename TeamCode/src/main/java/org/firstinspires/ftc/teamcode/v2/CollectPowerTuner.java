package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Robot;

/**
 * Live-tunes TeleOp V2's collecting powers (RT held, gate closed) with gamepad 1:
 * intake and transmission while collecting, and both again once the ball sensor sees a ball.
 * Collecting uses the same rule as TeleOp V2 (BioBuzzTeleOpV2.collectPower), so the values shown
 * under "Save to Robot.java" behave the same there. Nothing is saved on the robot: copy them into
 * Robot.java and redeploy. The gate stays closed; the shooter, turret and drive never move.
 *
 * Controls: hold RT collect, hold LT eject (full power), D-pad up/down pick a value,
 * D-pad left/right -/+ step, B step 0.05 / 0.01, X reset the picked value, Back reset all.
 */
@TeleOp(name = "Collect Power Tuner", group = "Test")
public class CollectPowerTuner extends LinearOpMode {
    public static final String[] NAMES = {
            "Collect: intake", "Collect: transmission", "Ball seen: intake", "Ball seen: transmission"};
    public static final String[] CONSTANTS = {
            "INTAKE_COLLECT_POWER", "TRANSMISSION_COLLECT_POWER",
            "INTAKE_BALL_SEEN_POWER", "TRANSMISSION_BALL_SEEN_POWER"};
    public static final double COARSE_STEP = 0.05, FINE_STEP = 0.01;
    static final int INTAKE_COLLECT = 0, TRANSMISSION_COLLECT = 1, INTAKE_SEEN = 2, TRANSMISSION_SEEN = 3;

    /** The values in Robot.java now, in NAMES order. */
    public static double[] codeValues() {
        return new double[]{Robot.INTAKE_COLLECT_POWER, Robot.TRANSMISSION_COLLECT_POWER,
                Robot.INTAKE_BALL_SEEN_POWER, Robot.TRANSMISSION_BALL_SEEN_POWER};
    }

    /** One D-pad tap: +/- step, clamped to 0..1, rounded to clean hundredths. */
    public static double adjusted(double value, double step, boolean down, boolean up) {
        double v = value + (up ? step : 0) - (down ? step : 0);
        v = Math.round(v * 100) / 100.0;
        return Math.max(0, Math.min(1, v));
    }

    /** Motor commands {intake, transmission} for the sticks/triggers and ball sensor, like TeleOp V2. */
    public static double[] powers(double[] values, boolean rt, boolean lt, boolean ballPresent) {
        double held = rt ? -Robot.INTAKE_POWER : lt ? Robot.INTAKE_POWER : 0;
        double intake = held, transmission;
        if (held < 0) transmission = ShotSequencerV2.INWARD_TRANSMISSION;
        else if (held > 0) transmission = -ShotSequencerV2.INWARD_TRANSMISSION;
        else {
            transmission = 0;
            intake = Robot.ballHoldIntake(0, false, ballPresent); // TeleOp V2's 0.15 hold with a ball seen.
        }
        intake = BioBuzzTeleOpV2.collectPower(intake, values[INTAKE_COLLECT], values[INTAKE_SEEN],
                ballPresent, held, false, false);
        transmission = BioBuzzTeleOpV2.collectPower(transmission, values[TRANSMISSION_COLLECT],
                values[TRANSMISSION_SEEN], ballPresent, held, false, false);
        return new double[]{intake, transmission};
    }

    @Override
    public void runOpMode() {
        Robot robot = new Robot();
        robot.initMechanismsOnly(hardwareMap, false); // Gate closes (if calibrated); turret encoder kept.
        double[] values = codeValues();
        int selected = 0;
        double step = COARSE_STEP;
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Collect Power Tuner ready. START, then hold RT to collect.");
        telemetry.addData("Ball sensor", robot.ballDistanceSensor != null ? "found" : "MISSING (ball-seen values never apply)");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                if (gamepad1.dpadUpWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
                if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % NAMES.length;
                values[selected] = adjusted(values[selected], step,
                        gamepad1.dpadLeftWasPressed(), gamepad1.dpadRightWasPressed());
                if (gamepad1.bWasPressed()) step = step == COARSE_STEP ? FINE_STEP : COARSE_STEP;
                if (gamepad1.xWasPressed()) values[selected] = codeValues()[selected];
                if (gamepad1.backWasPressed()) values = codeValues();

                robot.gateOpen = false;
                readBall(robot); // Same distance rule as TeleOp V2 (RobotV2.readBall).
                boolean rt = gamepad1.right_trigger > 0.2, lt = !rt && gamepad1.left_trigger > 0.2;
                double[] out = powers(values, rt, lt, robot.ballPresent);
                robot.intake.setPower(out[0]);
                robot.transmission.setPower(out[1]);

                telemetry.addData("Mode", rt ? (robot.ballPresent ? "COLLECTING - ball seen" : "COLLECTING")
                        : lt ? "EJECTING (full power)" : robot.ballPresent ? "idle - ball hold 0.15" : "idle");
                telemetry.addData("Ball sensor", robot.ballDistanceSensor == null ? "MISSING"
                        : String.format("%s  %.1f cm (ball < %.1f cm)", robot.ballPresent ? "BALL" : "none",
                        robot.ballDistanceCm, Robot.BALL_PRESENT_CM));
                telemetry.addData("Motors", "intake %.2f | transmission %.2f", Math.abs(out[0]), Math.abs(out[1]));
                telemetry.addData("Step", "%.2f (B toggles 0.05 / 0.01)", step);
                telemetry.addLine();
                double[] code = codeValues();
                for (int i = 0; i < NAMES.length; i++) {
                    telemetry.addLine(String.format("%s %-24s %.2f%s", i == selected ? ">>" : "  ", NAMES[i], values[i],
                            values[i] != code[i] ? String.format("  (code %.2f)", code[i]) : ""));
                }
                telemetry.addLine();
                telemetry.addLine("D-pad up/down pick | left/right -/+ | X reset picked | Back reset all");
                telemetry.addLine("RT collect | LT eject");
                telemetry.addLine();
                telemetry.addLine("Save to Robot.java:");
                for (int i = 0; i < NAMES.length; i++) {
                    telemetry.addLine(String.format("  %s = %.2f;", CONSTANTS[i], values[i]));
                }
                telemetry.update();
            }
        } finally {
            robot.intake.setPower(0);
            robot.transmission.setPower(0);
            if (robot.Limelight != null) robot.Limelight.stop(); // Robot.stop() needs drive motors.
        }
    }

    private static void readBall(Robot robot) {
        DistanceSensor sensor = robot.ballDistanceSensor;
        double d = sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM);
        robot.ballDistanceCm = d;
        robot.ballPresent = Double.isFinite(d) && d > 0 && d < Robot.BALL_PRESENT_CM;
    }
}
