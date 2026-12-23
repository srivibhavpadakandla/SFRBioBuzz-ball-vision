package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.FieldObstacles;

import java.util.Collections;
import java.util.List;

import bass.BassPlanner;

/** The way from one place on the field to another. */
final class RouteFinder {
    private static final double SHORTEST_INCHES = 0.01; // Pedro takes no line of zero length, not even just to turn
    // The robot turns to a ball on the way there if the ball is no farther aside than this
    private static final double ASIDE_DEGREES = 8;
    private static final double ASIDE_DEGREES_PER_INCH = 3; // so much more for each inch it is farther away than the run-in
    private static final double FACING_DEGREES = 2; // no farther aside than this is as good as straight ahead
    private static final double LEAST_TURNING = 0.3; // of the way, however short that is
    private static final int PLACES_TO_CHECK = 200; // along a way: an inch apart at most

    String last = "none yet"; // what kind of way it was, for the Driver Station

    /**
     * Worked out by Bass around the hives, flowers and walls and the nectar at these {x, y}, or through the nectar if
     * that leaves no way the robot fits through. If Bass finds none at all, a straight line, or null if that would hit
     * a hive, flower or wall.
     */
    Path around(Drivetrain drivetrain, Pose here, Pose spot, List<double[]> nectar) {
        Path way = byBass(drivetrain, here, spot, nectar);
        if (way == null && !nectar.isEmpty()) { // as when some lies on the spot itself
            way = byBass(drivetrain, here, spot, Collections.emptyList());
        }
        if (way != null) {
            return way;
        }
        if (!FieldObstacles.isClear(here, spot)) {
            last = "none: something is in the way (" + last + ")";
            return null;
        }
        return straight(here, spot, "(" + last + ")");
    }

    private Path byBass(Drivetrain drivetrain, Pose here, Pose spot, List<double[]> nectar) {
        last = "no Bass route all the way";
        try {
            BassPlanner planner = FieldObstacles.planner(nectar);
            Path planned = drivetrain.bassToPath(here, spot, planner);
            // Close to a hive or wall is inside Bass's keep-out zone; then its route stops short or starts
            // elsewhere, so only a route from here all the way to the spot is used.
            if (planned != null && FieldObstacles.routeJoins(planner.getResultList(), here.x(), here.y(), spot.x(), spot.y())) {
                Path way = planned.linear(here, spot);
                if (nectar.isEmpty() || fits(here, way)) {
                    last = "Bass, around the field and " + nectar.size() + " nectar";
                    return way;
                }
            }
        } catch (RuntimeException e) {
            last = "Bass failed: " + e.getMessage();
        }
        return null;
    }

    /**
     * True if the robot, turned as it will be along the way, keeps clear of the walls, hives and flowers. Bass only keeps
     * its centre 5.7 in from a wall, and its corners reach 11.4 in: past nectar beside a wall it could get stuck.
     */
    static boolean fits(Pose here, Path way) {
        double needed = FieldObstacles.clearanceNeeded(here);
        for (int i = 1; i <= PLACES_TO_CHECK; i++) {
            Pose there = way.get((double) i / PLACES_TO_CHECK);
            if (FieldObstacles.clearance(there.x(), there.y(), there.heading()) < needed) {
                return false;
            }
        }
        return true;
    }

    /**
     * Straight at a ball and over it, turning to it on the way. Null if the ball is too far aside for that, or if the
     * robot would hit something as it turns: then it has to turn to the ball on the spot first.
     */
    Path overBall(Pose here, double[] ball) {
        double aside = Math.abs(PickupGeometry.degreesToTheLeft(here, ball));
        double inches = Math.hypot(ball[0] - here.x(), ball[1] - here.y());
        if (aside > Math.max(ASIDE_DEGREES, (inches - PickupGeometry.RUN_IN_INCHES) * ASIDE_DEGREES_PER_INCH)) {
            return null;
        }
        Pose from = aside < FACING_DEGREES ? PickupGeometry.facing(here, ball) : here;
        Pose spot = PickupGeometry.pickupPose(from, ball);
        if (spot == null) {
            return null;
        }
        double length = Math.hypot(spot.x() - from.x(), spot.y() - from.y());
        double turned = Math.max(LEAST_TURNING, 1 - PickupGeometry.RUN_IN_INCHES / length); // by this much of the way
        Pose facing = PoseFactory.radians().of(from.x() + turned * (spot.x() - from.x()),
                from.y() + turned * (spot.y() - from.y()), spot.heading());
        double needed = FieldObstacles.clearanceNeeded(from);
        if (!FieldObstacles.isClear(from, facing, needed) || !FieldObstacles.isClear(facing, spot, needed)) {
            return null;
        }
        last = "straight at the ball";
        return Paths.line(from, spot).linear(from, spot, turned);
    }

    Path straight(Pose here, Pose spot, String why) {
        last = "straight " + why;
        boolean isOnlyATurn = Math.hypot(spot.x() - here.x(), spot.y() - here.y()) < SHORTEST_INCHES;
        Pose end = isOnlyATurn ? PoseFactory.radians().of(here.x() + SHORTEST_INCHES, here.y(), spot.heading()) : spot;
        return Paths.line(here, end).linear(here, spot);
    }
}
