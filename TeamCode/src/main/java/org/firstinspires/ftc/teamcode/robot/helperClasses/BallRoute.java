package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Picks which balls to get, and in what order, so the robot scores the most balls per second.
 * Counts the drive back and the time spent shooting, so a group beats a slightly closer single ball.
 */
public final class BallRoute {
    private static final int MOST_CONSIDERED = 7; // at most 1099 orders to compare

    /** How far the robot has to drive, in inches. Infinity means it can't get there. */
    public interface Legs {
        double fromStart(BallMap.Ball ball);

        double toHome(BallMap.Ball ball);
    }

    /** Straight lines, for when nothing is in the way. */
    public static Legs straight(final double[] start, final double[] home) {
        return new Legs() {
            @Override
            public double fromStart(BallMap.Ball ball) {
                return Math.hypot(ball.x - start[0], ball.y - start[1]);
            }

            @Override
            public double toHome(BallMap.Ball ball) {
                return Math.hypot(ball.x - home[0], ball.y - home[1]);
            }
        };
    }

    private final double inchesPerSecond;
    private final double secondsPerBall;
    private final double shootSeconds;

    public BallRoute(double inchesPerSecond, double secondsPerBall, double shootSeconds) {
        this.inchesPerSecond = inchesPerSecond;
        this.secondsPerBall = secondsPerBall;
        this.shootSeconds = shootSeconds;
    }

    /**
     * @param start       robot field {x, y}
     * @param legs        how far it is to each ball, and from there to where the robot shoots
     * @param carried     balls already in the robot
     * @param capacity    most balls the robot can hold
     * @param secondsLeft time to collect and be back at the shooting spot
     * @return the balls in order, or an empty list if none can be reached in time
     */
    public List<BallMap.Ball> best(List<BallMap.Ball> balls, double[] start, Legs legs,
                                   int carried, int capacity, double secondsLeft) {
        List<BallMap.Ball> near = new ArrayList<>(balls);
        Collections.sort(near, (a, b) -> Double.compare(
                Math.hypot(a.x - start[0], a.y - start[1]), Math.hypot(b.x - start[0], b.y - start[1])));
        if (near.size() > MOST_CONSIDERED) {
            near = near.subList(0, MOST_CONSIDERED);
        }
        List<BallMap.Ball> reachable = new ArrayList<>();
        for (BallMap.Ball ball : near) {
            if (legs.fromStart(ball) < Double.POSITIVE_INFINITY) {
                reachable.add(ball);
            }
        }
        Search search = new Search(reachable, legs, carried, capacity - carried, secondsLeft);
        search.extend(new ArrayList<>(), null, 0);
        return search.best;
    }

    private final class Search {
        final List<BallMap.Ball> options;
        final Legs legs;
        final int carried;
        final int room;
        final double secondsLeft;
        List<BallMap.Ball> best = new ArrayList<>();
        double bestRate = 0;

        Search(List<BallMap.Ball> options, Legs legs, int carried, int room, double secondsLeft) {
            this.options = options;
            this.legs = legs;
            this.carried = carried;
            this.room = room;
            this.secondsLeft = secondsLeft;
        }

        void extend(List<BallMap.Ball> route, BallMap.Ball last, double seconds) {
            if (route.size() >= room) {
                return;
            }
            for (BallMap.Ball ball : options) {
                if (route.contains(ball)) {
                    continue;
                }
                // Balls in one trip are close together, so a straight line between them is near enough
                double drive = last == null ? legs.fromStart(ball) : Math.hypot(ball.x - last.x, ball.y - last.y);
                double time = seconds + drive / inchesPerSecond + secondsPerBall;
                double timeHome = time + legs.toHome(ball) / inchesPerSecond;
                if (!(timeHome <= secondsLeft)) {
                    continue; // adding more balls can only make it later
                }
                List<BallMap.Ball> longer = new ArrayList<>(route);
                longer.add(ball);
                double rate = (carried + longer.size()) / (timeHome + shootSeconds);
                if (rate > bestRate) {
                    bestRate = rate;
                    best = longer;
                }
                extend(longer, ball, time);
            }
        }
    }
}
