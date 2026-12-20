package org.firstinspires.ftc.teamcode.robot.avoidance;

import java.util.ArrayList;
import java.util.List;

import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Obstacle;

/**
 * Puts the robots we see into the Bass planner, so planned paths go around them, and says when a
 * path already being followed has been blocked by one.
 */
public class PathGuard {
    private final Configuration configuration;
    private final List<Obstacle> fieldObstacles;

    /** Call once, on the planner's configuration, before any robot is added. */
    public PathGuard(Configuration configuration) {
        this.configuration = configuration;
        this.fieldObstacles = new ArrayList<>(configuration.obstacles);
    }

    /** Field structures as {minX, minY, maxX, maxY}, not inflated: a sighting inside one is not a robot. */
    public List<double[]> fieldStructureAreas() {
        List<double[]> areas = new ArrayList<>();
        double inflate = configuration.effectiveRobotRadius;
        for (Obstacle o : fieldObstacles) {
            areas.add(new double[] {
                    o.lowerLeftCorner.x + inflate, o.lowerLeftCorner.y + inflate,
                    o.upperRightCorner.x - inflate, o.upperRightCorner.y - inflate});
        }
        return areas;
    }

    /**
     * Replaces the robots the planner avoids. A moving robot is also kept out of where it is
     * going over the next PREDICT_HORIZON_S. The field's own obstacles are always kept.
     */
    public void setRobots(List<double[]> robots) {
        List<Obstacle> all = new ArrayList<>(fieldObstacles);
        double r = AvoidanceConfig.OTHER_RADIUS_IN;
        for (double[] robot : withPredictions(robots)) {
            all.add(new Obstacle(new Node2D(robot[0] - r, robot[1] - r), 2 * r, 2 * r,
                    configuration.effectiveRobotRadius));
        }
        configuration.updateObstacles(all);
    }

    /**
     * True when the rest of a planned path (its corner points, from where the robot is now) passes
     * closer than {@link AvoidanceConfig#PATH_BLOCKED_IN} to any robot.
     */
    public static boolean isBlocked(double robotX, double robotY, List<double[]> pathPoints, List<double[]> robots) {
        if (pathPoints == null || pathPoints.isEmpty() || robots.isEmpty()) {
            return false;
        }
        robots = withPredictions(robots);
        int nearest = 0;
        double nearestDist = Double.POSITIVE_INFINITY;
        for (int i = 0; i < pathPoints.size(); i++) {
            double d = Math.hypot(pathPoints.get(i)[0] - robotX, pathPoints.get(i)[1] - robotY);
            if (d < nearestDist) {
                nearestDist = d;
                nearest = i;
            }
        }
        // Start from the segment the robot is on: the corner before the closest one.
        double ax = robotX;
        double ay = robotY;
        for (int i = Math.max(1, nearest); i < pathPoints.size(); i++) {
            double bx = pathPoints.get(i)[0];
            double by = pathPoints.get(i)[1];
            for (double[] robot : robots) {
                if (distToSegment(robot[0], robot[1], ax, ay, bx, by) < AvoidanceConfig.PATH_BLOCKED_IN) {
                    return true;
                }
            }
            ax = bx;
            ay = by;
        }
        return false;
    }

    /**
     * The robots, plus where each moving one will be every PREDICT_STEP_S up to PREDICT_HORIZON_S
     * if it keeps its speed and direction, stopping at the field wall. Robots are {x, y} or
     * {x, y, vx, vy}; a robot without a speed is taken to be standing still.
     */
    public static List<double[]> withPredictions(List<double[]> robots) {
        List<double[]> out = new ArrayList<>();
        double size = AvoidanceConfig.FIELD_SIZE_IN;
        for (double[] r : robots) {
            out.add(new double[] {r[0], r[1]});
            if (r.length < 4 || Math.hypot(r[2], r[3]) < AvoidanceConfig.MOVING_SPEED_IN_S) {
                continue;
            }
            for (double t = AvoidanceConfig.PREDICT_STEP_S; t <= AvoidanceConfig.PREDICT_HORIZON_S + 1e-9;
                 t += AvoidanceConfig.PREDICT_STEP_S) {
                double px = Math.max(0, Math.min(size, r[0] + r[2] * t));
                double py = Math.max(0, Math.min(size, r[1] + r[3] * t));
                out.add(new double[] {px, py});
            }
        }
        return out;
    }

    static double distToSegment(double px, double py, double ax, double ay, double bx, double by) {
        double vx = bx - ax;
        double vy = by - ay;
        double len2 = vx * vx + vy * vy;
        double t = len2 < 1e-9 ? 0 : Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / len2));
        return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
    }
}
