package org.firstinspires.ftc.teamcode.robot.fsd;

import java.util.List;

/**
 * The checks every self-driven move goes through, whoever chose it (scripted cycle or network):
 * the target is kept inside the field walls and out of field structures, and any part of the
 * move that heads at a robot too close is removed. The network cannot turn these off.
 */
public final class SafetyFilter {
    /** Our centre stays this far from the walls (half our 18.4 in width plus a margin). */
    public static final double WALL_MARGIN_IN = 10;
    /** Do not drive toward a robot closer than this, centre to centre. */
    public static final double ROBOT_CLEARANCE_IN = 26;

    private SafetyFilter() {
    }

    /** The target, moved inside the walls and out of any structure area {x0, y0, x1, y1}. */
    public static double[] clampTarget(double x, double y, List<double[]> structures) {
        double max = Features.FIELD_IN - WALL_MARGIN_IN;
        double cx = Math.max(WALL_MARGIN_IN, Math.min(max, x));
        double cy = Math.max(WALL_MARGIN_IN, Math.min(max, y));
        for (double[] a : structures) {
            if (cx > a[0] && cx < a[2] && cy > a[1] && cy < a[3]) {
                // Push out through the nearest edge.
                double left = cx - a[0];
                double right = a[2] - cx;
                double down = cy - a[1];
                double up = a[3] - cy;
                double m = Math.min(Math.min(left, right), Math.min(down, up));
                if (m == left) {
                    cx = a[0];
                } else if (m == right) {
                    cx = a[2];
                } else if (m == down) {
                    cy = a[1];
                } else {
                    cy = a[3];
                }
            }
        }
        return new double[] {cx, cy};
    }

    /**
     * A field velocity with the part that heads at any too-close robot {x, y, ...} removed.
     * Moving away or sideways is still allowed, so the robot can get out of the way.
     */
    public static double[] filterVelocity(double vx, double vy, double x, double y, List<double[]> robots) {
        double outX = vx;
        double outY = vy;
        for (double[] r : robots) {
            double dx = r[0] - x;
            double dy = r[1] - y;
            double d = Math.hypot(dx, dy);
            if (d >= ROBOT_CLEARANCE_IN || d < 1e-6) {
                continue;
            }
            double ux = dx / d;
            double uy = dy / d;
            double toward = outX * ux + outY * uy;
            if (toward > 0) {
                outX -= toward * ux;
                outY -= toward * uy;
            }
        }
        return new double[] {outX, outY};
    }
}
