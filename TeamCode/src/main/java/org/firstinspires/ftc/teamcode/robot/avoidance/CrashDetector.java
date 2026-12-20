package org.firstinspires.ftc.teamcode.robot.avoidance;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Notices from odometry alone that an automatic drive ran into something: no camera needed, so
 * it also catches robots behind or beside us and anything else we hit.
 *
 * <ul>
 *   <li><b>Stall:</b> the robot is meant to be driving, is not near its goal and not turning, but
 *       has barely moved for {@link AvoidanceConfig#STALL_TIME_S}.</li>
 *   <li><b>Bump:</b> while driving fast, speed falls by most of itself within
 *       {@link AvoidanceConfig#BUMP_WINDOW_S}. Pedro brakes smoothly; a hit stops us at once.</li>
 * </ul>
 *
 * <p>Both are ignored close to the goal, where Pedro slows down and settles on purpose.
 * Pure: poses and time in, a crash (with the direction we were going) out.
 */
public class CrashDetector {
    /** What we hit, and which way it is from us (a unit vector on the field). */
    public static final class Crash {
        public final String kind;
        public final double dirX;
        public final double dirY;

        Crash(String kind, double dirX, double dirY) {
            this.kind = kind;
            this.dirX = dirX;
            this.dirY = dirY;
        }
    }

    /** A gap longer than this between updates means we were not driving: start over. */
    private static final double MAX_GAP_S = 0.25;

    private double lastX;
    private double lastY;
    private double lastHeading;
    private double lastS = Double.NaN;
    private double speed;
    private double turnRate;
    private double moveDirX;
    private double moveDirY;
    private double drivingSinceS = Double.NaN;
    private double slowSinceS = Double.NaN;
    private double quietUntilS = Double.NEGATIVE_INFINITY;
    /** Recent {time, speed}, for the bump check. */
    private final Deque<double[]> recent = new ArrayDeque<>();

    /**
     * Call every loop.
     *
     * @param driving true while an automatic drive is meant to be moving us
     * @param goalX where the drive is going, or NaN when unknown
     * @return the crash, or null
     */
    public Crash update(double x, double y, double headingRad, double goalX, double goalY,
                        boolean driving, double nowS) {
        boolean fresh = Double.isNaN(lastS) || nowS - lastS > MAX_GAP_S || nowS <= lastS;
        if (!fresh) {
            measure(x, y, headingRad, nowS);
        } else {
            speed = 0;
            turnRate = 0;
            recent.clear();
        }
        lastX = x;
        lastY = y;
        lastHeading = headingRad;
        lastS = nowS;

        if (!driving || fresh) {
            drivingSinceS = driving ? nowS : Double.NaN;
            slowSinceS = Double.NaN;
            return null;
        }
        if (Double.isNaN(drivingSinceS)) {
            drivingSinceS = nowS;
        }
        boolean nearGoal = !Double.isNaN(goalX)
                && Math.hypot(goalX - x, goalY - y) < AvoidanceConfig.CRASH_IGNORE_NEAR_GOAL_IN;
        if (nearGoal || nowS < quietUntilS) {
            slowSinceS = Double.NaN;
            return null;
        }

        Crash bump = checkBump();
        if (bump != null) {
            return report(bump, nowS);
        }
        return report(checkStall(x, y, goalX, goalY, nowS), nowS);
    }

    private void measure(double x, double y, double headingRad, double nowS) {
        double dt = nowS - lastS;
        double dx = x - lastX;
        double dy = y - lastY;
        double raw = Math.hypot(dx, dy) / dt;
        double a = AvoidanceConfig.CRASH_SPEED_SMOOTHING;
        speed = a * speed + (1 - a) * raw;
        double dh = Math.atan2(Math.sin(headingRad - lastHeading), Math.cos(headingRad - lastHeading));
        turnRate = a * turnRate + (1 - a) * Math.abs(dh) / dt;
        if (raw > AvoidanceConfig.STALL_SPEED_IN_S) {
            moveDirX = dx / Math.hypot(dx, dy);
            moveDirY = dy / Math.hypot(dx, dy);
        }
        recent.addLast(new double[] {nowS, speed});
        while (!recent.isEmpty() && nowS - recent.peekFirst()[0] > AvoidanceConfig.BUMP_WINDOW_S) {
            recent.removeFirst();
        }
    }

    private Crash checkBump() {
        double peak = 0;
        for (double[] r : recent) {
            peak = Math.max(peak, r[1]);
        }
        if (peak >= AvoidanceConfig.BUMP_MIN_SPEED_IN_S
                && speed < peak * (1 - AvoidanceConfig.BUMP_DROP_FRACTION)
                && (moveDirX != 0 || moveDirY != 0)) {
            return new Crash("bump", moveDirX, moveDirY);
        }
        return null;
    }

    private Crash checkStall(double x, double y, double goalX, double goalY, double nowS) {
        boolean slow = speed < AvoidanceConfig.STALL_SPEED_IN_S
                && turnRate < Math.toRadians(AvoidanceConfig.STALL_TURN_DEG_S);
        if (!slow) {
            slowSinceS = Double.NaN;
            return null;
        }
        if (Double.isNaN(slowSinceS)) {
            slowSinceS = nowS;
        }
        boolean longEnough = nowS - slowSinceS >= AvoidanceConfig.STALL_TIME_S
                && nowS - drivingSinceS >= AvoidanceConfig.STALL_TIME_S;
        if (!longEnough) {
            return null;
        }
        // Stuck: the thing is most likely between us and where we are trying to go.
        double dirX = moveDirX;
        double dirY = moveDirY;
        if (!Double.isNaN(goalX) && Math.hypot(goalX - x, goalY - y) > 1e-6) {
            dirX = (goalX - x) / Math.hypot(goalX - x, goalY - y);
            dirY = (goalY - y) / Math.hypot(goalX - x, goalY - y);
        }
        if (dirX == 0 && dirY == 0) {
            return null;
        }
        return new Crash("stall", dirX, dirY);
    }

    private Crash report(Crash crash, double nowS) {
        if (crash != null) {
            quietUntilS = nowS + AvoidanceConfig.CRASH_COOLDOWN_S;
            slowSinceS = Double.NaN;
            recent.clear();
        }
        return crash;
    }

    /** Forget everything, e.g. when the driver takes over. */
    public void reset() {
        lastS = Double.NaN;
        drivingSinceS = Double.NaN;
        slowSinceS = Double.NaN;
        quietUntilS = Double.NEGATIVE_INFINITY;
        recent.clear();
        speed = 0;
        turnRate = 0;
        moveDirX = 0;
        moveDirY = 0;
    }

    /** Smoothed speed in in/s, for telemetry. */
    public double speed() {
        return speed;
    }
}
