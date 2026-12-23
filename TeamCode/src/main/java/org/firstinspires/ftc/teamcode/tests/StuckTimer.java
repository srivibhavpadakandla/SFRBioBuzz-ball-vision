package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.FieldObstacles;

/**
 * Notices when the robot isn't getting anywhere, though it should be. It goes by how far the robot got and not by
 * its speed, because the speed of a robot that shakes is never quite zero. Times are in seconds.
 */
final class StuckTimer {
    static final double SECONDS = 1; // hardly moving for this long means stuck

    private Pose from;
    private double sinceSeconds;

    /** The robot stands still on purpose, or has only just been told to go somewhere. */
    void restart(Pose here, double nowSeconds) {
        from = here;
        sinceSeconds = nowSeconds;
    }

    /** Every loop while it should be moving. Less than these inches in SECONDS is stuck; turning counts, by how far its corners go. */
    boolean isStuck(Pose here, double inches, double nowSeconds) {
        if (from == null || movedInches(from, here) >= inches) {
            restart(here, nowSeconds);
        }
        return nowSeconds - sinceSeconds > SECONDS;
    }

    private static double movedInches(Pose from, Pose to) {
        double turned = Math.toRadians(Math.abs(PickupGeometry.headingChangeDegrees(from.heading(), to.heading())));
        return Math.hypot(to.x() - from.x(), to.y() - from.y()) + turned * FieldObstacles.EFFECTIVE_RADIUS;
    }
}
