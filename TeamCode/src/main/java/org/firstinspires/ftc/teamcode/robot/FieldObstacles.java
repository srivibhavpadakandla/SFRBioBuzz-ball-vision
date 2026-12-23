package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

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
 * Bass keeps a circle clear of them. Close to them, clearance() and isClear() tell whether the robot itself
 * fits, taken as the square inside that circle.
 */
public final class FieldObstacles {
    public static final double FIELD_INCHES = 141.5;
    /** As AutoBase: the robot's size as a circle, in inches. */
    public static final double EFFECTIVE_RADIUS = 11.4160520652;
    static final double BALL_INCHES = 5;
    /** The robot keeps this far from everything; neither this map nor the odometry is exact. */
    public static final double CLEAR_INCHES = 1;
    private static final double HALF_SIDE = EFFECTIVE_RADIUS / Math.sqrt(2);
    private static final double HIVE_MARGIN = EFFECTIVE_RADIUS + 4.5;
    // {x0, y0, x1, y1}
    private static final double[][] HIVES = {{46, 50, 48.6, 91.4}, {93.9, 50, 96.5, 91.4}};
    private static final double[][] FLOWERS = {{43.4, 137.7, 50.1, 141.5}, {137.7, 91.4, 141.5, 98.1},
            {91.15, 0, 97.8, 3.8}, {0, 43.65, 3.8, 50.35}};

    private FieldObstacles() {
    }

    /** Hives, flowers and walls, as in AutoBase.initBass (without its alliance and auto-side blocks). */
    public static List<Obstacle> fixed() {
        double r = EFFECTIVE_RADIUS;
        List<Obstacle> obstacles = new ArrayList<>();
        for (double[] hive : HIVES) {
            obstacles.add(box(hive, HIVE_MARGIN));
        }
        for (double[] flower : FLOWERS) {
            obstacles.add(box(flower, r + CLEAR_INCHES)); // more than AutoBase, or its corners could touch as it turns
        }
        // walls
        obstacles.add(new Obstacle(new Node2D(0, 0), 0, FIELD_INCHES, r / 2));
        obstacles.add(new Obstacle(new Node2D(0, FIELD_INCHES), FIELD_INCHES, 0.0, r / 2));
        obstacles.add(new Obstacle(new Node2D(0, 0), FIELD_INCHES, 0.0, r / 2));
        obstacles.add(new Obstacle(new Node2D(FIELD_INCHES, 0.0), 0.0, FIELD_INCHES, r / 2));
        return obstacles;
    }

    private static Obstacle box(double[] b, double margin) {
        return new Obstacle(new Node2D(b[0], b[1]), b[2] - b[0], b[3] - b[1], margin);
    }

    /** Inches between the robot, turned to its heading, and the nearest wall, hive or flower. Below 0 they overlap. */
    public static double clearance(double x, double y, double headingRadians) {
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        double reach = HALF_SIDE * (Math.abs(cos) + Math.abs(sin)); // of its corners, along x and y alike
        double least = Math.min(Math.min(x, FIELD_INCHES - x), Math.min(y, FIELD_INCHES - y)) - reach;
        for (double[][] boxes : new double[][][] {HIVES, FLOWERS}) {
            for (double[] b : boxes) {
                double halfX = (b[2] - b[0]) / 2;
                double halfY = (b[3] - b[1]) / 2;
                double dx = x - b[0] - halfX;
                double dy = y - b[1] - halfY;
                // Two boxes are as far apart as the widest gap seen along any of their sides
                double alongField = Math.max(Math.abs(dx) - halfX, Math.abs(dy) - halfY) - reach;
                double ahead = Math.abs(dx * cos + dy * sin) - halfX * Math.abs(cos) - halfY * Math.abs(sin);
                double aside = Math.abs(dy * cos - dx * sin) - halfX * Math.abs(sin) - halfY * Math.abs(cos);
                least = Math.min(least, Math.max(alongField, Math.max(ahead, aside) - HALF_SIDE));
            }
        }
        return least;
    }

    /** Inches between everything and the circle the robot's corners make as it turns on the spot. Below 0 they would hit. */
    public static double roomAround(double x, double y) {
        return toNearest(x, y) - EFFECTIVE_RADIUS;
    }

    /** True if a ball with this radius could lie there: it may touch a wall, a hive's leg or a flower, but not be partly in it. */
    public static boolean hasRoomForBall(double x, double y, double radius) {
        return toNearest(x, y) > radius - 0.01;
    }

    /** Inches between this spot and the nearest wall, hive or flower. */
    private static double toNearest(double x, double y) {
        double least = Math.min(Math.min(x, FIELD_INCHES - x), Math.min(y, FIELD_INCHES - y));
        for (double[][] boxes : new double[][][] {HIVES, FLOWERS}) {
            for (double[] b : boxes) {
                double dx = Math.max(0, Math.max(b[0] - x, x - b[2]));
                double dy = Math.max(0, Math.max(b[1] - y, y - b[3]));
                least = Math.min(least, Math.hypot(dx, dy));
            }
        }
        return least;
    }

    /**
     * True if the robot can drive straight from here to there, turning evenly on the way, and keep CLEAR_INCHES
     * from everything. Where it is nearer than that already, it must not get any nearer.
     */
    public static boolean isClear(Pose here, Pose there) {
        return isClear(here, there, clearanceNeeded(here));
    }

    /** The same, keeping this many inches from everything; less than 0 lets it overlap by that much. */
    public static boolean isClear(Pose here, Pose there, double needed) {
        double turn = Math.IEEEremainder(there.heading() - here.heading(), 2 * Math.PI);
        double dx = there.x() - here.x();
        double dy = there.y() - here.y();
        int steps = (int) Math.ceil(Math.hypot(dx, dy) + Math.abs(turn) * EFFECTIVE_RADIUS); // an inch at a time
        for (int i = 1; i <= steps; i++) {
            double t = (double) i / steps;
            if (clearance(here.x() + dx * t, here.y() + dy * t, here.heading() + turn * t) < needed) {
                return false;
            }
        }
        return true;
    }

    /** How far to keep from everything on a drive from here. */
    public static double clearanceNeeded(Pose here) {
        return Math.min(CLEAR_INCHES, clearance(here.x(), here.y(), here.heading()) - 0.01); // or it may never leave
    }

    /** {x, y} of the nearest place where the robot can turn all the way round and Bass can start: here, if it can. */
    public static double[] roomToTurn(double x, double y) {
        double r = EFFECTIVE_RADIUS + 2 * CLEAR_INCHES; // it doesn't stop exactly there
        double[] place = {x, y};
        for (double[] hive : HIVES) {
            place = outOf(hive, HIVE_MARGIN, place);
        }
        for (double[] flower : FLOWERS) {
            place = outOf(flower, r, place);
        }
        return new double[] {Math.max(r, Math.min(FIELD_INCHES - r, place[0])), Math.max(r, Math.min(FIELD_INCHES - r, place[1]))};
    }

    /** The nearest place outside a box with this margin round it. */
    private static double[] outOf(double[] b, double margin, double[] place) {
        double left = place[0] - (b[0] - margin);
        double right = b[2] + margin - place[0];
        double down = place[1] - (b[1] - margin);
        double up = b[3] + margin - place[1];
        double least = Math.min(Math.min(left, right), Math.min(down, up));
        if (least <= 0) {
            return place;
        }
        if (least == left || least == right) {
            return new double[] {least == left ? place[0] - left : place[0] + right, place[1]};
        }
        return new double[] {place[0], least == down ? place[1] - down : place[1] + up};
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
