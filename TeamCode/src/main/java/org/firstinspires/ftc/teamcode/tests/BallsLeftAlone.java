package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

/** Balls the robot has tried to get and couldn't, and those it has gone round to already. {x, y} on the field. */
final class BallsLeftAlone {
    private static final double SAME_BALL_INCHES = 6; // seen this near to where a ball was, it is the same one
    private static final double NEWS_INCHES = 2; // if it is this far from where it seemed to be, going round again may work

    private final List<double[]> fromHere = new ArrayList<>();
    private final List<double[]> gaveUpOn = new ArrayList<>(); // since it last got a ball
    private final List<double[]> wentRoundTo = new ArrayList<>(); // since it last got a ball
    private final List<double[]> drivenOver = new ArrayList<>(); // since one last went in
    private final List<double[]> drivenOverTwice = new ArrayList<>(); // for nothing, since one last went in

    /** The robot bumped into something on the way to it. Nor will it go round to it, until it has got a ball. */
    void giveUpOn(double[] ball) {
        fromHere.add(ball);
        gaveUpOn.add(ball);
    }

    boolean has(double[] ball) {
        return isIn(fromHere, ball, SAME_BALL_INCHES) || isIn(drivenOverTwice, ball, SAME_BALL_INCHES);
    }

    int count() {
        return fromHere.size() + drivenOverTwice.size();
    }

    /** From its new place there may be a way to them. */
    void robotMoved() {
        fromHere.clear();
    }

    /**
     * The robot drove its intake over it, so it should have it. If it did that before and saw it there again, it gives up
     * on it. If it is counting, it also knows that none went in, and leaves it alone wherever it goes from here: that
     * may only look like a ball.
     */
    void droveOver(double[] ball, boolean isCounting) {
        if (isIn(drivenOver, ball, SAME_BALL_INCHES)) {
            if (isCounting) {
                drivenOverTwice.add(ball);
            } else {
                giveUpOn(ball);
            }
        } else {
            drivenOver.add(ball);
            gaveUpOn.clear();
            wentRoundTo.clear();
        }
    }

    /** A ball went in, or the driver took over: each of them is worth another try. */
    void forget() {
        fromHere.clear();
        gaveUpOn.clear();
        wentRoundTo.clear();
        drivenOver.clear();
        drivenOverTwice.clear();
    }

    /**
     * Where to go to get to one of these balls, or null. It goes round to each only once, or it could keep on for ever;
     * but again if the ball turns out to lie a little elsewhere.
     */
    Pose placeToTakeOneFrom(Pose here, List<double[]> balls, List<double[]> nectar) {
        for (double[] ball : balls) {
            boolean isNoUse = isIn(gaveUpOn, ball, SAME_BALL_INCHES) || isIn(drivenOverTwice, ball, SAME_BALL_INCHES)
                    || isIn(wentRoundTo, ball, NEWS_INCHES);
            Pose place = isNoUse ? null : PickupGeometry.placeToTakeItFrom(here, ball, nectar);
            if (place != null) {
                wentRoundTo.add(ball);
                return place;
            }
        }
        return null;
    }

    static boolean isSame(double[] a, double[] b) {
        return isWithin(SAME_BALL_INCHES, a, b);
    }

    private static boolean isWithin(double inches, double[] a, double[] b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1]) < inches;
    }

    private static boolean isIn(List<double[]> balls, double[] ball, double inches) {
        for (double[] b : balls) {
            if (isWithin(inches, b, ball)) {
                return true;
            }
        }
        return false;
    }
}
