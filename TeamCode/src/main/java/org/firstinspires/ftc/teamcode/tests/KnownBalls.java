package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.PoseHistory;

import java.util.ArrayList;
import java.util.List;

/**
 * Every ball the camera has seen, until the robot has it or the camera shows that it is gone. So the robot can go
 * from one ball straight to the next, also if that is out of view by then. It remembers nectar the same way, because it
 * can't take that in and shouldn't push it along. Balls are {x, y} on the field.
 */
final class KnownBalls {
    // Seen this near to where a ball was, it is the same one. Distances are less exact from far away.
    private static final double SAME_BALL_INCHES = 6;
    private static final double SAME_BALL_SHARE = 0.1; // and this much of the distance more
    // A ball this well inside the camera's view should be in the picture. If it isn't, so many times in a row, it is gone.
    private static final double IN_VIEW_FROM_INCHES = 9; // ahead of the camera
    private static final double IN_VIEW_TO_INCHES = 48;
    private static final double IN_VIEW_DEGREES = 18; // to either side
    private static final int GONE_AFTER_MISSES = 3;
    private static final double TURN_DEGREES_PER_SECOND = 64; // at SearchTurn.POWER, in the simulator
    private static final double WORTH_CHANGING_SECONDS = 0.5; // sooner than the ball it is going for

    private List<Ball> pollen = new ArrayList<>();
    private List<Ball> nectar = new ArrayList<>();
    private double lastPictureSeconds = Double.NaN;

    private static final class Ball {
        final double[] place;
        final int misses; // in a row

        Ball(double[] place, int misses) {
            this.place = place;
            this.misses = misses;
        }
    }

    /** Every loop, with where the robot is and was. Returns whether there was a new picture. */
    boolean update(ElementVision vision, Pose here, PoseHistory poses) {
        double takenSeconds = vision.getPictureSeconds();
        boolean isNew = !Double.isNaN(takenSeconds) && takenSeconds != lastPictureSeconds;
        if (isNew) {
            lastPictureSeconds = takenSeconds;
            see(vision.getPollenSeen(), vision.getNectarSeen(), poses.at(takenSeconds));
        }
        removeTaken(here);
        return isNew;
    }

    /** A new picture, taken with the robot there. Each ball in it is {degrees to the right, inches ahead of the camera}. */
    void see(List<double[]> pollenSeen, List<double[]> nectarSeen, Pose then) {
        pollen = after(pollen, pollenSeen, then);
        nectar = after(nectar, nectarSeen, then);
    }

    private static List<Ball> after(List<Ball> before, List<double[]> seen, Pose then) {
        List<Ball> now = new ArrayList<>();
        List<Ball> notSeen = new ArrayList<>(before);
        for (double[] ball : seen) {
            double[] place = PickupGeometry.ballOnField(then.x(), then.y(), then.heading(), ball[0], ball[1]);
            now.add(new Ball(place, 0));
            notSeen.remove(nearest(notSeen, place, SAME_BALL_INCHES + SAME_BALL_SHARE * ball[1]));
        }
        for (Ball ball : notSeen) {
            int misses = ball.misses + (shouldBeInView(ball.place, then) ? 1 : 0);
            if (misses < GONE_AFTER_MISSES) {
                now.add(new Ball(ball.place, misses));
            }
        }
        return now;
    }

    /** What is in the intake or under the robot by now is no longer there to go to, or to steer clear of. */
    void removeTaken(Pose here) {
        pollen.removeIf(ball -> PickupGeometry.isTaken(here, ball.place));
        nectar.removeIf(ball -> PickupGeometry.isTaken(here, ball.place));
    }

    /**
     * The ball the robot can have soonest by turning to it and driving straight at it; null if there is none.
     * @param goingFor the one it is going for already, or null. It only changes to another that is clearly sooner.
     */
    double[] best(Pose here, BallsLeftAlone leftAlone, double[] goingFor) {
        return best(here, leftAlone, goingFor, false);
    }

    /**
     * The same while it is driving to one. It could take that one when it set off, so now only nectar can be in the
     * way. Near a wall or a hive's leg it can be a close thing, and a slightly different picture shouldn't stop it.
     */
    double[] bestOnTheWay(Pose here, BallsLeftAlone leftAlone, double[] drivingTo) {
        return best(here, leftAlone, drivingTo, true);
    }

    private double[] best(Pose here, BallsLeftAlone leftAlone, double[] goingFor, boolean isOnTheWay) {
        double[] best = null;
        double soonest = Double.POSITIVE_INFINITY;
        List<double[]> toSteerClearOf = nectar();
        for (Ball ball : pollen) {
            boolean isGoingForIt = goingFor != null && BallsLeftAlone.isSame(ball.place, goingFor);
            double seconds = secondsTo(here, ball.place) - (isGoingForIt ? WORTH_CHANGING_SECONDS : 0);
            if (seconds < soonest && !leftAlone.has(ball.place) && (isGoingForIt && isOnTheWay
                    ? PickupGeometry.isClearOfNectar(here, ball.place, toSteerClearOf)
                    : PickupGeometry.canTakeStraight(here, ball.place, toSteerClearOf))) {
                soonest = seconds;
                best = ball.place;
            }
        }
        return best;
    }

    List<double[]> pollen() {
        return places(pollen);
    }

    List<double[]> nectar() {
        return places(nectar);
    }

    private static List<double[]> places(List<Ball> balls) {
        List<double[]> places = new ArrayList<>();
        for (Ball ball : balls) {
            places.add(ball.place);
        }
        return places;
    }

    /** The one of these that is nearest to a place, or null if none is within that many inches. */
    private static Ball nearest(List<Ball> balls, double[] place, double withinInches) {
        Ball nearest = null;
        double least = withinInches;
        for (Ball ball : balls) {
            double inches = Math.hypot(ball.place[0] - place[0], ball.place[1] - place[1]);
            if (inches < least) {
                least = inches;
                nearest = ball;
            }
        }
        return nearest;
    }

    private static boolean shouldBeInView(double[] ball, Pose from) {
        double toTheLeft = Math.toRadians(PickupGeometry.degreesToTheLeft(from, ball));
        double distance = Math.hypot(ball[0] - from.x(), ball[1] - from.y());
        double aheadOfCamera = distance * Math.cos(toTheLeft) - PickupGeometry.CAMERA_FORWARD_INCHES;
        double off = Math.abs(Math.toDegrees(Math.atan2(distance * Math.sin(toTheLeft), aheadOfCamera)));
        return aheadOfCamera > IN_VIEW_FROM_INCHES && aheadOfCamera < IN_VIEW_TO_INCHES && off < IN_VIEW_DEGREES;
    }

    private static double secondsTo(Pose here, double[] ball) {
        return Math.abs(PickupGeometry.degreesToTheLeft(here, ball)) / TURN_DEGREES_PER_SECOND
                + Math.hypot(ball[0] - here.x(), ball[1] - here.y()) / ElementVisionTest.BALL_SPEED_INCHES_PER_SECOND;
    }
}
