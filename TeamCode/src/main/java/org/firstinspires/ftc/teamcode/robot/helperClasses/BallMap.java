package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.ArrayList;
import java.util.List;

/**
 * Remembers where balls are on the field, including ones the camera can no longer see.
 * A ball counts after several sightings, and goes away when it's collected, when the camera
 * looks at its spot and it isn't there, or when the sighting is too old.
 */
public final class BallMap {

    /** A ball at field x, y. The id stays the same while it rolls. */
    public static final class Ball {
        public final int id;
        public final double x;
        public final double y;

        public Ball(int id, double x, double y) {
            this.id = id;
            this.x = x;
            this.y = y;
        }
    }

    /** Says whether the camera should have seen a ball at this spot in the latest picture. */
    public interface View {
        boolean covers(double x, double y);
    }

    private static final class Track {
        final Ball ball;
        final int hits;
        final int misses;
        final double lastSeen;

        Track(Ball ball, int hits, int misses, double lastSeen) {
            this.ball = ball;
            this.hits = hits;
            this.misses = misses;
            this.lastSeen = lastSeen;
        }
    }

    private static final double FOLLOW_WEIGHT = 0.6;

    private final double sameBallRadius;
    private final int hitsToConfirm;
    private final int missesToDrop;
    private final double forgetAfterSeconds;
    private final List<double[]> skipped = new ArrayList<>();
    private List<Track> tracks = new ArrayList<>();
    private int nextId = 1;

    public BallMap(double sameBallRadius, int hitsToConfirm, int missesToDrop, double forgetAfterSeconds) {
        this.sameBallRadius = sameBallRadius;
        this.hitsToConfirm = hitsToConfirm;
        this.missesToDrop = missesToDrop;
        this.forgetAfterSeconds = forgetAfterSeconds;
    }

    /** Call once per new picture with every ball's field {x, y}. */
    public void update(List<double[]> seen, double nowSeconds, View view) {
        List<Track> unmatched = new ArrayList<>(tracks);
        List<Track> next = new ArrayList<>();
        for (double[] spot : seen) {
            Track match = closest(unmatched, spot[0], spot[1], sameBallRadius);
            if (match == null) {
                next.add(new Track(new Ball(nextId++, spot[0], spot[1]), 1, 0, nowSeconds));
                continue;
            }
            unmatched.remove(match);
            // Plain average while confirming, then follow a rolling ball closely enough not to lose it
            double weight = match.hits < hitsToConfirm ? 1.0 / (match.hits + 1) : FOLLOW_WEIGHT;
            Ball moved = new Ball(match.ball.id,
                    match.ball.x + weight * (spot[0] - match.ball.x),
                    match.ball.y + weight * (spot[1] - match.ball.y));
            next.add(new Track(moved, match.hits + 1, 0, nowSeconds));
        }
        for (Track old : unmatched) {
            int misses = old.misses + (view.covers(old.ball.x, old.ball.y) ? 1 : 0);
            if (misses < missesToDrop && nowSeconds - old.lastSeen <= forgetAfterSeconds) {
                next.add(new Track(old.ball, old.hits, misses, old.lastSeen));
            }
        }
        tracks = next;
    }

    /** Every ball seen often enough to trust, without the skipped ones. */
    public List<Ball> balls() {
        List<Ball> confirmed = new ArrayList<>();
        for (Track track : tracks) {
            if (track.hits >= hitsToConfirm && !isSkipped(track.ball)) {
                confirmed.add(track.ball);
            }
        }
        return confirmed;
    }

    /** @return where this ball is now, or null if it's gone */
    public Ball get(int id) {
        for (Ball ball : balls()) {
            if (ball.id == id) {
                return ball;
            }
        }
        return null;
    }

    /** Forgets the ball closest to the intake. Call when the storage count goes up. */
    public void collected(double intakeX, double intakeY, double within) {
        List<Track> next = new ArrayList<>(tracks);
        next.remove(closest(tracks, intakeX, intakeY, within));
        tracks = next;
    }

    /** Stops offering balls at this spot. Call when picking one up failed twice. */
    public void skip(Ball ball) {
        skipped.add(new double[] {ball.x, ball.y});
    }

    private boolean isSkipped(Ball ball) {
        for (double[] spot : skipped) {
            if (Math.hypot(spot[0] - ball.x, spot[1] - ball.y) <= sameBallRadius) {
                return true;
            }
        }
        return false;
    }

    private static Track closest(List<Track> candidates, double x, double y, double limit) {
        Track best = null;
        double bestDistance = limit;
        for (Track track : candidates) {
            double distance = Math.hypot(track.ball.x - x, track.ball.y - y);
            if (distance <= bestDistance) {
                best = track;
                bestDistance = distance;
            }
        }
        return best;
    }
}
