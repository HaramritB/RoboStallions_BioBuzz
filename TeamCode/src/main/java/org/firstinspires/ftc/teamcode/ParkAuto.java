package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Park-only auto (team request 2026-12-06). The robot starts pressed square into the far-wall corner on
 * the parking-zone side (the re-localize corner, FieldGeometry.parkCornerPose(): (8.83, 132.67), facing
 * the far wall) and drives straight back to AutoPath's park spot (9.91, 114.85) in the far half of the
 * parking zone, heading held at 90 deg. Drive only: no shooter, intake or turret power. The flower
 * ramp is commanded OFF as soon as INIT is pressed and held OFF until the OpMode ends.
 *
 * Like AutoPath it hands TeleOp its starting point: the Pedro pose is written into the Pinpoint, which
 * no TeleOp resets (TeleOp V2 reads it as its field pose; the original TeleOps use its heading), and
 * the turret encoder count at START is carried as TeleOp V2's turret zero (point the turret straight
 * BACKWARD during INIT, as for AutoPath).
 */
@Autonomous(name = "Park Auto (far corner)", group = "Autonomous")
public final class ParkAuto extends LinearOpMode {
    private static final PoseFactory POSES = PoseFactory.degrees();
    static final Pose START = startPose();
    static final Pose PARK = AutoPath.POINT_14;

    private static Pose startPose() {
        double[] corner = FieldGeometry.parkCornerPose();
        return POSES.of(corner[0], corner[1], Math.toDegrees(corner[2]));
    }

    /** Straight from the corner to the park spot, still facing the far wall (drives backward). */
    static Path parkPath() {
        return line(START, PARK).constant(START);
    }

    /** START: the TeleOp that follows uses this encoder count as its turret zero (pointing backward). */
    static void carryTurretZero(DcMotorEx turret) {
        if (turret != null) Robot.carriedTurretReferenceTicks = turret.getCurrentPosition();
    }

    @Override
    public void runOpMode() {
        // Flower OFF the moment INIT is pressed, held OFF (PWM re-sent if dropped) for the whole run.
        FlowerLever flower = null;
        try {
            flower = FlowerLever.map(hardwareMap);
            flower.setDeployed(false);
            flowerStatus = "OFF (held for the whole run)";
        } catch (RuntimeException missing) { // Parking matters more than the flower: drive anyway.
            flowerStatus = "NOT FOUND: " + missing.getMessage();
        }
        Scheduler.reset();
        Follower follower = Constants.create(hardwareMap);
        DcMotorEx turret = hardwareMap.tryGet(DcMotorEx.class, "turret");
        Command route = null;
        try {
            follower.setPose(START);
            while (opModeInInit()) {
                follower.localizer.update(); // Read only; never run the drive controller in INIT.
                holdOff(flower);
                publish(follower, turret, "INIT: robot square in the far corner, facing the far wall");
                idle();
            }
            waitForStart();
            if (!opModeIsActive()) return;
            holdOff(flower);
            carryTurretZero(turret);
            route = follow(follower, AutoPath.atRouteSpeed(parkPath()));
            Scheduler.schedule(route);
            while (opModeIsActive() && Scheduler.isScheduled(route)) {
                follower.update();
                Scheduler.execute();
                holdOff(flower);
                publish(follower, turret, "Driving to park");
                idle();
            }
            AutoPath.stopDrive(follower);
            while (opModeIsActive()) { // Parked: keep showing the pose TeleOp will start from.
                follower.localizer.update();
                holdOff(flower);
                publish(follower, turret, "Parked");
                idle();
            }
        } finally {
            try { if (route != null) Scheduler.cancel(route); }
            finally {
                Scheduler.reset();
                try { if (flower != null) flower.stop(); } // stop() = OFF.
                finally { AutoPath.stopDrive(follower); }
            }
        }
    }

    /** Keeps the flower OFF: re-commands OFF if anything changed it and re-sends PWM if the hub dropped it. */
    static void holdOff(FlowerLever flower) {
        if (flower == null) return;
        if (flower.deployed()) flower.setDeployed(false);
        flower.refresh();
    }

    private String flowerStatus = "not mapped";

    private void publish(Follower follower, DcMotorEx turret, String status) {
        telemetry.addData("Park Auto", status);
        telemetry.addData("Flower", flowerStatus);
        telemetry.addData("Start", "(%.2f, %.2f) facing %.0f deg", START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.addData("Park", "(%.2f, %.2f) facing %.0f deg", PARK.x(), PARK.y(), Math.toDegrees(PARK.heading()));
        telemetry.addData("Turret zero", turret == null ? "no turret motor: TeleOp uses its INIT position"
                : "point turret straight BACKWARD before START (carried into TeleOp)");
        Pose pose = follower.pose();
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("TeleOp", "pose and turret zero carry over: do not re-localize unless it drifted");
        telemetry.update();
    }
}
