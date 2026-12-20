package org.firstinspires.ftc.teamcode.robot.avoidance;

import java.util.List;

/**
 * Teleop assist: trims the driver's stick push so the robot does not drive into another robot.
 *
 * <p>Only the part of the push that points at a nearby robot is reduced, more the closer it is,
 * down to none at {@link AvoidanceConfig#STOP_GAP_IN}. Driving sideways or away is never touched,
 * and neither is turning, so the driver can always get out. Part of the blocked push is turned
 * into sliding around the robot, toward the side the driver is already leaning.
 *
 * <p>Pure math, no hardware: robot-relative commands in, robot-relative commands out.
 */
public final class AvoidanceAssist {
    private static final double NO_LEAN = 0.05;

    private AvoidanceAssist() {
    }

    public static final class Result {
        /** Robot-relative push forward, after the assist. */
        public final double forward;
        /** Robot-relative push to the left, after the assist. */
        public final double left;
        /** Share of the driver's push the assist took away, 0..1. */
        public final double blockedShare;
        /** Gap to the closest robot in inches, or +infinity when none is known. */
        public final double nearestGapIn;

        Result(double forward, double left, double blockedShare, double nearestGapIn) {
            this.forward = forward;
            this.left = left;
            this.blockedShare = blockedShare;
            this.nearestGapIn = nearestGapIn;
        }
    }

    /**
     * @param forward driver push forward, robot-relative, -1..1
     * @param left driver push left, robot-relative, -1..1
     * @param robotX our field x, inches
     * @param robotY our field y, inches
     * @param headingRad our heading, radians
     * @param robots other robots' centres, field {x, y}
     */
    public static Result filter(double forward, double left,
                                double robotX, double robotY, double headingRad,
                                List<double[]> robots) {
        double asked = Math.hypot(forward, left);
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double removedTotal = 0;
        double nearestGap = Double.POSITIVE_INFINITY;
        double span = Math.max(1e-6, AvoidanceConfig.SLOW_START_GAP_IN - AvoidanceConfig.STOP_GAP_IN);

        for (double[] other : robots) {
            double dx = other[0] - robotX;
            double dy = other[1] - robotY;
            // Field offset turned into our robot's frame.
            double ahead = dx * cos + dy * sin;
            double toLeft = -dx * sin + dy * cos;
            double dist = Math.hypot(ahead, toLeft);
            // Our rectangle seen in the direction of the other robot, plus its radius.
            double gap = dist - AvoidanceConfig.ourExtentIn(Math.atan2(toLeft, ahead)) - AvoidanceConfig.OTHER_RADIUS_IN;
            nearestGap = Math.min(nearestGap, gap);
            if (gap >= AvoidanceConfig.SLOW_START_GAP_IN || dist < 1e-6) {
                continue;
            }
            double ux = ahead / dist;
            double uy = toLeft / dist;
            double toward = forward * ux + left * uy;
            if (toward <= 0) {
                continue; // moving sideways or away: leave it alone
            }
            double keep = clamp((gap - AvoidanceConfig.STOP_GAP_IN) / span, 0, 1);
            double removed = (1 - keep) * toward;
            forward -= removed * ux;
            left -= removed * uy;
            removedTotal += removed;

            // Slide around, toward the side the driver already leans to.
            double tx = -uy;
            double ty = ux;
            double lean = forward * tx + left * ty;
            if (Math.abs(lean) > NO_LEAN) {
                double slide = AvoidanceConfig.SLIDE_GAIN * removed * Math.signum(lean);
                forward += slide * tx;
                left += slide * ty;
            }
        }

        // Sliding never makes the robot faster than the driver asked.
        double now = Math.hypot(forward, left);
        if (now > asked && now > 1e-9) {
            forward *= asked / now;
            left *= asked / now;
        }
        double share = asked > 1e-9 ? clamp(removedTotal / asked, 0, 1) : 0;
        return new Result(forward, left, share, nearestGap);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
