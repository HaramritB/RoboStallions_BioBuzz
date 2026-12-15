package org.firstinspires.ftc.teamcode.v2;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

/**
 * Same as BioBuzz Red TeleOp V2, but while shooting the transmission pauses between balls until the
 * flywheel is back within the feed threshold (Robot.FEED_WAIT_FOR_FLYWHEEL on for this OpMode only).
 */
@TeleOp(name = "BioBuzz Red TeleOp V2 Feed Wait", group = "Competition")
public final class BioBuzzRedTeleOpV2FeedWait extends BioBuzzTeleOpV2 {
    @Override
    protected Robot.Alliance teleOpAlliance() {
        return Robot.Alliance.RED;
    }

    @Override
    protected boolean feedWaitForFlywheel() {
        return true;
    }
}
