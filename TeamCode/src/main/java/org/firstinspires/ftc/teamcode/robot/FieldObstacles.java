package org.firstinspires.ftc.teamcode.robot;

import java.util.ArrayList;
import java.util.List;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;
import bass.mapping.Obstacle;

/**
 * What Bass has to route around: the field's fixed obstacles (the same hives, flowers and walls as
 * AutoBase.initBass), plus anything seen while driving, such as nectar balls our robot can't pick up.
 */
public final class FieldObstacles {
    public static final double FIELD_INCHES = 141.5;
    /** As AutoBase: the robot's size as a circle, in inches. */
    public static final double EFFECTIVE_RADIUS = 11.4160520652;
    static final double BALL_INCHES = 5;

    private FieldObstacles() {
    }

    /** Hives, flowers and walls, as in AutoBase.initBass (without its alliance and auto-side blocks). */
    public static List<Obstacle> fixed() {
        double r = EFFECTIVE_RADIUS;
        List<Obstacle> obstacles = new ArrayList<>();
        // hives
        obstacles.add(new Obstacle(new Node2D(46, 50), 2.6, 41.4, r + 4.5));
        obstacles.add(new Obstacle(new Node2D(93.9, 50), 2.6, 41.4, r + 4.5));
        // flowers
        obstacles.add(new Obstacle(new Node2D(43.4, 137.7), 6.7, 3.8, r - 1.5));
        obstacles.add(new Obstacle(new Node2D(137.7, 91.4), 3.8, 6.7, r - 1.5));
        obstacles.add(new Obstacle(new Node2D(91.15, 0), 6.65, 3.8, r - 1.5));
        obstacles.add(new Obstacle(new Node2D(0, 43.65), 3.8, 6.7, r - 1.5));
        // walls
        obstacles.add(new Obstacle(new Node2D(0, 0), 0, FIELD_INCHES, r / 2));
        obstacles.add(new Obstacle(new Node2D(0, FIELD_INCHES), FIELD_INCHES, 0.0, r / 2));
        obstacles.add(new Obstacle(new Node2D(0, 0), FIELD_INCHES, 0.0, r / 2));
        obstacles.add(new Obstacle(new Node2D(FIELD_INCHES, 0.0), 0.0, FIELD_INCHES, r / 2));
        return obstacles;
    }

    /** A ball at a field spot, as an obstacle the robot keeps clear of. */
    public static Obstacle ball(double x, double y) {
        return new Obstacle(new Node2D(x - BALL_INCHES / 2, y - BALL_INCHES / 2), BALL_INCHES, BALL_INCHES,
                EFFECTIVE_RADIUS);
    }

    /** True if a Bass route starts at (x0, y0) and ends at (x1, y1), within an inch. */
    public static boolean routeJoins(List<Node2D> route, double x0, double y0, double x1, double y1) {
        if (route == null || route.size() < 2) {
            return false;
        }
        Node2D first = route.get(0);
        Node2D last = route.get(route.size() - 1);
        return Math.hypot(first.x - x0, first.y - y0) < 1 && Math.hypot(last.x - x1, last.y - y1) < 1;
    }

    /** A planner for the fixed obstacles plus the extra ones (field spots of balls to avoid, {x, y}). */
    public static BassPlanner planner(List<double[]> ballsToAvoid) {
        List<Obstacle> obstacles = fixed();
        for (double[] b : ballsToAvoid) {
            obstacles.add(ball(b[0], b[1]));
        }
        Configuration configuration = new Configuration(EFFECTIVE_RADIUS,
                new Bounds(new Node2D(0, 0), FIELD_INCHES, FIELD_INCHES));
        configuration.updateObstacles(obstacles);
        return new BassPlanner(configuration);
    }
}
