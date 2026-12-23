package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.FieldObstacles;

import java.util.List;

/** Where the robot has to be to take a ball off the floor, and whether it is there. Inches on the field, headings in radians. */
final class PickupGeometry {
    // Where things are on the robot, in inches ahead of its centre. The intake is from the CAD. The camera
    // is the mount the CAD suggests; measure the real one. Both are taken to be on the centre line.
    static final double CAMERA_FORWARD_INCHES = 10;
    static final double INTAKE_FORWARD_INCHES = 7.6;
    static final double DRIVE_PAST_INCHES = 4; // the intake roller goes this far past the ball
    private static final double ROLLER_REACH_INCHES = 1; // or, by a wall, stops this short of it: it still squeezes the ball (from the CAD it only touches it at 1.5)
    private static final double TAKEN_INCHES = INTAKE_FORWARD_INCHES + ROLLER_REACH_INCHES + 1; // a ball nearer to the centre is in the intake, or under the robot
    /** The end of a drive to a ball: straight at it, with no more turning or aiming. The camera is about to lose it there. */
    static final double RUN_IN_INCHES = 15;
    private static final double BALL_RADIUS_INCHES = 1.4;
    private static final double OFF_INCHES = 8; // the camera puts a ball at most this far off: one seen farther behind a wall is outside the field
    private static final double RUN_UP_INCHES = 24; // from here the camera sees a ball straight ahead
    private static final double STOPS_OFF_INCHES = 2; // Pedro stops within this of where it was sent

    private PickupGeometry() {
    }

    /**
     * {x, y} on the field of a ball the camera sees txDegrees to the right, aheadOfCameraInches ahead of it. The
     * distance is not exact, least of all while the robot drives. So if that would be in a wall or just behind it, the
     * ball lies against the wall; and if it would be in a hive's leg or a flower, it lies in front of that.
     */
    static double[] ballOnField(double x, double y, double headingRadians, double txDegrees, double aheadOfCameraInches) {
        double ahead = CAMERA_FORWARD_INCHES + aheadOfCameraInches;
        double toTheRight = aheadOfCameraInches * Math.tan(Math.toRadians(txDegrees));
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        double[] ball = {onField(x + ahead * cos + toTheRight * sin), onField(y + ahead * sin - toTheRight * cos)};
        double sight = headingRadians - Math.toRadians(txDegrees); // the way the camera looks at it
        for (double nearer = 0; nearer <= OFF_INCHES; nearer += 0.5) {
            double[] inFront = {ball[0] - nearer * Math.cos(sight), ball[1] - nearer * Math.sin(sight)};
            if (FieldObstacles.hasRoomForBall(inFront[0], inFront[1], BALL_RADIUS_INCHES)) {
                return inFront;
            }
        }
        return ball;
    }

    private static double onField(double inches) {
        double nearest = Math.max(BALL_RADIUS_INCHES, Math.min(FieldObstacles.FIELD_INCHES - BALL_RADIUS_INCHES, inches));
        return Math.abs(nearest - inches) < OFF_INCHES ? nearest : inches;
    }

    /** How far the robot has to turn to face the ball, in degrees; less than 0 is to the right. */
    static double degreesToTheLeft(Pose here, double[] ball) {
        return headingChangeDegrees(here.heading(), facing(here, ball).heading());
    }

    /** Here, but turned to face the ball. */
    static Pose facing(Pose here, double[] ball) {
        return pose(here.x(), here.y(), Math.atan2(ball[1] - here.y(), ball[0] - here.x()));
    }

    /** {x, y, heading} for the robot's centre that puts the intake DRIVE_PAST_INCHES beyond the ball, driving straight at it. */
    static double[] pickupSpot(double x, double y, double[] ball) {
        double direction = Math.atan2(ball[1] - y, ball[0] - x);
        double travel = Math.max(0, Math.hypot(ball[0] - x, ball[1] - y) - INTAKE_FORWARD_INCHES + DRIVE_PAST_INCHES);
        return new double[] {x + travel * Math.cos(direction), y + travel * Math.sin(direction), direction};
    }

    /** True if the robot can drive straight at the ball from here, once it faces it, without pushing any of this nectar along. */
    static boolean canTakeStraight(Pose here, double[] ball, List<double[]> nectar) {
        Pose facing = facing(here, ball);
        Pose spot = pickupPose(facing, ball);
        return spot != null && FieldObstacles.isClear(facing, spot) && isClearOfNectar(here, ball, nectar);
    }

    /** True if driving straight at the ball from here would push none of this nectar along. */
    static boolean isClearOfNectar(Pose here, double[] ball, List<double[]> nectar) {
        Pose facing = facing(here, ball);
        double inches = Math.hypot(ball[0] - here.x(), ball[1] - here.y());
        for (double[] n : nectar) {
            double degrees = degreesToTheLeft(facing, n);
            double ahead = Math.hypot(n[0] - here.x(), n[1] - here.y()) * Math.cos(Math.toRadians(degrees));
            if (ElementVision.isInTheWay(0, inches, degrees, ahead)) {
                return false;
            }
        }
        return true;
    }

    /**
     * That spot, or as near to it as a wall, hive or flower behind the ball allows. Null if they keep the
     * intake from getting to the ball from this side.
     */
    static Pose pickupPose(Pose here, double[] ball) {
        double clearInches = FieldObstacles.clearanceNeeded(here);
        double[] spot = pickupSpot(here.x(), here.y(), ball);
        for (double back = 0; back <= DRIVE_PAST_INCHES + ROLLER_REACH_INCHES; back += 0.5) {
            double x = spot[0] - back * Math.cos(spot[2]);
            double y = spot[1] - back * Math.sin(spot[2]);
            if (FieldObstacles.clearance(x, y, spot[2]) >= clearInches) {
                return pose(x, y, spot[2]);
            }
        }
        return null;
    }

    /** The nearest place with room to turn from where the robot can drive straight at the ball; null if there is none. */
    static Pose placeToTakeItFrom(Pose here, double[] ball, List<double[]> nectar) {
        Pose nearest = null;
        for (int degrees = 0; degrees < 360; degrees += 15) {
            double heading = Math.toRadians(degrees);
            Pose place = pose(ball[0] - RUN_UP_INCHES * Math.cos(heading), ball[1] - RUN_UP_INCHES * Math.sin(heading), heading);
            double[] roomy = FieldObstacles.roomToTurn(place.x(), place.y());
            if (roomy[0] != place.x() || roomy[1] != place.y() || nearest != null && place.distance(here) >= nearest.distance(here)) {
                continue;
            }
            if (canTakeItFromAround(place, ball, nectar)) {
                nearest = place;
            }
        }
        return nearest;
    }

    /** The robot doesn't stop exactly at the place: true if it can still take the ball from STOPS_OFF_INCHES to any side of it. */
    private static boolean canTakeItFromAround(Pose place, double[] ball, List<double[]> nectar) {
        for (int degrees = 0; degrees < 360; degrees += 45) {
            double side = Math.toRadians(degrees);
            Pose here = pose(place.x() + STOPS_OFF_INCHES * Math.cos(side), place.y() + STOPS_OFF_INCHES * Math.sin(side), place.heading());
            if (!canTakeStraight(here, ball, nectar)) {
                return false;
            }
        }
        return true;
    }

    /** True if the ball is in the intake or under the robot, so the robot has it by now. */
    static boolean isTaken(Pose here, double[] ball) {
        return Math.hypot(ball[0] - here.x(), ball[1] - here.y()) < TAKEN_INCHES;
    }

    /** Within 4 inches and 10 degrees. */
    static boolean isAt(Pose here, Pose goal) {
        return Math.hypot(here.x() - goal.x(), here.y() - goal.y()) < 4
                && Math.abs(headingChangeDegrees(here.heading(), goal.heading())) < 10;
    }

    /** How far the robot turned between two headings, in degrees from -180 to 180, the short way round. */
    static double headingChangeDegrees(double fromRadians, double toRadians) {
        double degrees = Math.toDegrees(toRadians - fromRadians) % 360;
        if (degrees > 180) {
            return degrees - 360;
        }
        return degrees <= -180 ? degrees + 360 : degrees;
    }

    private static Pose pose(double x, double y, double headingRadians) {
        return PoseFactory.degrees().of(x, y, Math.toDegrees(headingRadians));
    }
}
