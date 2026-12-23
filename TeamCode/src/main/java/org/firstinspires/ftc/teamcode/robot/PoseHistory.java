package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

/**
 * Where the robot was over the last second or so. A camera picture is already old when the ball model is
 * done with it, so what it shows has to be placed from where the robot was then.
 */
public class PoseHistory {
    private static final double EVERY_SECONDS = 0.02; // PositionHistory keeps 64, so this goes back 1.3 seconds

    private final PositionHistory x = new PositionHistory();
    private final PositionHistory y = new PositionHistory();
    private final PositionHistory headingRadians = new PositionHistory(); // without the jump from 360 degrees to 0
    private double lastSeconds = Double.NEGATIVE_INFINITY;
    private double lastHeading = 0;

    /** Call every loop. */
    public void record(double seconds, Pose pose) {
        if (seconds - lastSeconds < EVERY_SECONDS) {
            return;
        }
        lastSeconds = seconds;
        lastHeading += Math.IEEEremainder(pose.heading() - lastHeading, 2 * Math.PI);
        x.record(seconds, pose.x());
        y.record(seconds, pose.y());
        headingRadians.record(seconds, lastHeading);
    }

    /** Where it was then. Before the first record: at the first; after the last: at the last. */
    public Pose at(double seconds) {
        return new Pose(x.at(seconds), y.at(seconds), headingRadians.at(seconds));
    }
}
