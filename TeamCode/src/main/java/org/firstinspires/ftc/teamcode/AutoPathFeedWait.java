package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Same as AutoPath, but while shooting the transmission pauses between balls until the flywheel is
 * back within the feed threshold (BioBuzzAutoConfig.FEED_WAIT_FOR_FLYWHEEL on for this OpMode only).
 * Each pause uses up part of the fixed feed windows, so watch that every volley still empties.
 */
@Autonomous(name = "AutoPath Feed Wait", group = "Autonomous")
public final class AutoPathFeedWait extends AutoPath {
    @Override
    protected boolean feedWaitForFlywheel() {
        return true;
    }
}
