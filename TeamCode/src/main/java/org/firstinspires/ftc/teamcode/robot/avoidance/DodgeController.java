package org.firstinspires.ftc.teamcode.robot.avoidance;

import java.util.List;

/**
 * Decides, each loop of an automatic drive, whether to keep going, get out of another robot's
 * way, re-plan, or carry on with the drive after a dodge.
 *
 * <p>A robot is a threat when it is very close, or coming at us fast enough to reach us soon.
 * The dodge spot is a short step away from it, inside the field, clear of field structures and
 * of where the other robots will be, leaning toward where we were going. Once there (or after a
 * timeout) the caller plans to its goal again and carries on.
 *
 * <p>Pure: positions and time in, a decision out. Robots are {x, y, vx, vy}.
 */
public class DodgeController {
    public enum Action {
        /** Nothing to do: keep following. */
        CONTINUE,
        /** Drive to {@link #escapePoint()} now. */
        DODGE,
        /** A robot is on the path: plan to the goal again. */
        REPLAN,
        /** The dodge is over: plan to the goal again and carry on. */
        RESUME
    }

    private static final double[] DODGE_ANGLES_DEG = {0, 45, -45, 90, -90, 135, -135};

    private final List<double[]> structures;
    private boolean dodging;
    private double dodgeStartS;
    private double[] escape;
    private int dodgesInARow;
    private double lastReplanS = Double.NEGATIVE_INFINITY;
    /** After the most dodges in a row, no new dodge before this time: carry on with the drive. */
    private double noDodgeUntilS = Double.NEGATIVE_INFINITY;
    private double headingRad;

    /** @param structures field structures as {minX, minY, maxX, maxY}, never a dodge spot */
    public DodgeController(List<double[]> structures) {
        this.structures = structures;
    }

    /**
     * @param goalX where the drive is going, or NaN when it has no goal (holding still)
     * @param pathPoints the rest of the planned path, or null
     */
    public Action step(double x, double y, double headingRad, double goalX, double goalY,
                       List<double[]> robots, List<double[]> pathPoints, double nowS) {
        this.headingRad = headingRad;
        if (dodging) {
            boolean reached = Math.hypot(escape[0] - x, escape[1] - y) < AvoidanceConfig.DODGE_REACHED_IN;
            boolean timedOut = nowS - dodgeStartS > AvoidanceConfig.DODGE_TIMEOUT_S;
            if (!reached && !timedOut) {
                return Action.CONTINUE;
            }
            dodging = false;
            if (dodgesInARow < AvoidanceConfig.MAX_DODGES_IN_A_ROW) {
                if (startDodge(x, y, goalX, goalY, robots, nowS)) {
                    return Action.DODGE;
                }
            } else {
                noDodgeUntilS = nowS + AvoidanceConfig.DODGE_TIMEOUT_S;
                dodgesInARow = 0;
            }
            return Action.RESUME;
        }
        if (nowS >= noDodgeUntilS && startDodge(x, y, goalX, goalY, robots, nowS)) {
            return Action.DODGE;
        }
        if (mostUrgentThreat(x, y, headingRad, robots) == null) {
            dodgesInARow = 0;
        }
        if (nowS - lastReplanS >= AvoidanceConfig.REPLAN_MIN_INTERVAL_S
                && PathGuard.isBlocked(x, y, pathPoints, robots)) {
            lastReplanS = nowS;
            return Action.REPLAN;
        }
        return Action.CONTINUE;
    }

    private boolean startDodge(double x, double y, double goalX, double goalY, List<double[]> robots, double nowS) {
        double[] threat = mostUrgentThreat(x, y, headingRad, robots);
        if (threat == null) {
            return false;
        }
        double[] spot = escapePoint(x, y, headingRad, goalX, goalY, threat, robots, structures);
        if (spot == null) {
            return false;
        }
        escape = spot;
        dodging = true;
        dodgeStartS = nowS;
        dodgesInARow++;
        return true;
    }

    /**
     * After a crash: back away from what we hit, along the way we came. Afterwards it ends like a
     * dodge, with RESUME. False when there is no room behind us (then just re-plan).
     *
     * @param dirX unit vector from us toward what we hit
     */
    public boolean startBackOff(double x, double y, double headingRad, double dirX, double dirY, double nowS) {
        this.headingRad = headingRad;
        double halfX = halfSizeX(headingRad);
        double halfY = halfSizeY(headingRad);
        for (double step = AvoidanceConfig.CRASH_BACKOFF_IN; step >= AvoidanceConfig.CRASH_BACKOFF_IN / 2; step -= 2) {
            double bx = x - dirX * step;
            double by = y - dirY * step;
            if (insideField(bx, by, halfX, halfY) && !insideStructure(bx, by, halfX, halfY, structures)) {
                escape = new double[] {bx, by};
                dodging = true;
                dodgeStartS = nowS;
                dodgesInARow++;
                return true;
            }
        }
        return false;
    }

    public boolean isDodging() {
        return dodging;
    }

    public double[] escapePoint() {
        return escape;
    }

    public void reset() {
        dodging = false;
        escape = null;
        dodgesInARow = 0;
        noDodgeUntilS = Double.NEGATIVE_INFINITY;
    }

    /** The robot we most need to get away from now, or null when none is a threat. */
    static double[] mostUrgentThreat(double x, double y, double headingRad, List<double[]> robots) {
        double[] worst = null;
        double worstTime = Double.POSITIVE_INFINITY;
        for (double[] r : robots) {
            double dx = x - r[0];
            double dy = y - r[1];
            double dist = Math.hypot(dx, dy);
            // Direction to the other robot in our own frame, to size our rectangle that way.
            double toThem = Math.atan2(-dy, -dx) - headingRad;
            double gap = dist - AvoidanceConfig.ourExtentIn(toThem) - AvoidanceConfig.OTHER_RADIUS_IN;
            double closing = dist < 1e-6 ? 0 : (r[2] * dx + r[3] * dy) / dist;
            double timeToContact;
            if (gap < AvoidanceConfig.DODGE_GAP_IN) {
                timeToContact = 0;
            } else if (closing > AvoidanceConfig.DODGE_CLOSING_SPEED_IN_S
                    && gap / closing < AvoidanceConfig.DODGE_TIME_TO_CONTACT_S) {
                timeToContact = gap / closing;
            } else {
                continue;
            }
            if (timeToContact < worstTime) {
                worstTime = timeToContact;
                worst = r;
            }
        }
        return worst;
    }

    /** Best spot one step away from the threat, or null when every direction is blocked. */
    static double[] escapePoint(double x, double y, double headingRad, double goalX, double goalY, double[] threat,
                                List<double[]> robots, List<double[]> structures) {
        double away = Math.atan2(y - threat[1], x - threat[0]);
        boolean hasGoal = !Double.isNaN(goalX) && Math.hypot(goalX - x, goalY - y) > 1e-6;
        double goalAngle = hasGoal ? Math.atan2(goalY - y, goalX - x) : 0;
        // We keep our heading while dodging, so our rectangle at the spot is known exactly.
        double need = AvoidanceConfig.DODGE_CLEARANCE_IN;
        double halfX = halfSizeX(headingRad);
        double halfY = halfSizeY(headingRad);
        double[] best = null;
        double bestScore = Double.NEGATIVE_INFINITY;
        for (double deg : DODGE_ANGLES_DEG) {
            double a = away + Math.toRadians(deg);
            double cx = x + AvoidanceConfig.DODGE_STEP_IN * Math.cos(a);
            double cy = y + AvoidanceConfig.DODGE_STEP_IN * Math.sin(a);
            if (!insideField(cx, cy, halfX, halfY) || insideStructure(cx, cy, halfX, halfY, structures)) {
                continue;
            }
            double clearance = Double.POSITIVE_INFINITY;
            for (double[] r : robots) {
                double t = AvoidanceConfig.DODGE_LOOKAHEAD_S;
                double px = r[0] + r[2] * t;
                double py = r[1] + r[3] * t;
                // Gap between our rectangle at the spot and their circle where they will be.
                double toThem = Math.atan2(py - cy, px - cx) - headingRad;
                double gap = Math.hypot(cx - px, cy - py) - AvoidanceConfig.ourExtentIn(toThem)
                        - AvoidanceConfig.OTHER_RADIUS_IN;
                clearance = Math.min(clearance, gap);
                // The way there must not cut through another robot (the threat is behind us).
                if (r != threat && PathGuard.distToSegment(px, py, x, y, cx, cy)
                        < AvoidanceConfig.ourRadiusIn() + AvoidanceConfig.OTHER_RADIUS_IN) {
                    clearance = Double.NEGATIVE_INFINITY;
                }
            }
            if (clearance < need) {
                continue;
            }
            double score = Math.min(clearance, 3 * need + 10)
                    + (hasGoal ? AvoidanceConfig.DODGE_STEP_IN * 0.5 * Math.cos(a - goalAngle) : 0);
            if (score > bestScore) {
                bestScore = score;
                best = new double[] {cx, cy};
            }
        }
        return best;
    }

    /** Half our size along the field's x axis, turned to this heading. */
    static double halfSizeX(double headingRad) {
        return Math.abs(AvoidanceConfig.OUR_HALF_LENGTH_IN * Math.cos(headingRad))
                + Math.abs(AvoidanceConfig.OUR_HALF_WIDTH_IN * Math.sin(headingRad));
    }

    /** Half our size along the field's y axis, turned to this heading. */
    static double halfSizeY(double headingRad) {
        return Math.abs(AvoidanceConfig.OUR_HALF_LENGTH_IN * Math.sin(headingRad))
                + Math.abs(AvoidanceConfig.OUR_HALF_WIDTH_IN * Math.cos(headingRad));
    }

    private static boolean insideField(double x, double y, double halfX, double halfY) {
        double size = AvoidanceConfig.FIELD_SIZE_IN;
        double m = AvoidanceConfig.FIELD_EDGE_MARGIN_IN;
        return x >= halfX + m && y >= halfY + m && x <= size - halfX - m && y <= size - halfY - m;
    }

    private static boolean insideStructure(double x, double y, double halfX, double halfY, List<double[]> structures) {
        for (double[] s : structures) {
            if (x >= s[0] - halfX && x <= s[2] + halfX && y >= s[1] - halfY && y <= s[3] + halfY) {
                return true;
            }
        }
        return false;
    }
}
