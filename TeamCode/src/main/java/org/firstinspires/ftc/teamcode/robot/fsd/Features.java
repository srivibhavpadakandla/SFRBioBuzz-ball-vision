package org.firstinspires.ftc.teamcode.robot.fsd;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/**
 * Turns a {@link WorldState} into the fixed list of numbers the network reads.
 *
 * <p>Everything is put in the RED frame first: a blue robot sees the field mirrored left to right,
 * so one network drives both alliances and every match teaches it, whichever colour we were.
 * Numbers are scaled to about -1..1.
 */
public final class Features {
    /** Bump this when the layout below changes: an old model must not read new features. */
    public static final int VERSION = 2;
    public static final double FIELD_IN = 141.5;
    public static final int MAX_BALLS = 4;
    public static final int MAX_ROBOTS = 2;
    private static final int POSE_COUNT = 10;
    private static final int PER_BALL = 4;
    private static final int PER_ROBOT = 5;
    private static final int STATE_COUNT = 1;
    public static final int SIZE = POSE_COUNT + MAX_BALLS * PER_BALL + MAX_ROBOTS * PER_ROBOT + STATE_COUNT;

    private static final double SPEED_SCALE = 60;
    private static final double TURN_SCALE = 6;
    private static final double RANGE_SCALE = 72;
    /** Balls farther than this are left out: the network only ever saw closer ones (sim.py CAMERA_RANGE). */
    public static final double BALL_RANGE_IN = 72;
    private static final double MATCH_S = 120;
    private static final double FULL = 4;

    private Features() {
    }

    /** Field x in the red frame. Mirroring is its own inverse. */
    public static double mirrorX(double x, boolean blue) {
        return blue ? FIELD_IN - x : x;
    }

    public static double mirrorHeading(double heading, boolean blue) {
        return blue ? Math.PI - heading : heading;
    }

    public static double[] encode(WorldState w) {
        double[] f = new double[SIZE];
        boolean b = w.blue;
        double x = mirrorX(w.x, b);
        double h = mirrorHeading(w.heading, b);
        double flip = b ? -1 : 1;
        int i = 0;
        f[i++] = x / FIELD_IN;
        f[i++] = w.y / FIELD_IN;
        f[i++] = Math.sin(h);
        f[i++] = Math.cos(h);
        f[i++] = flip * w.vx / SPEED_SCALE;
        f[i++] = w.vy / SPEED_SCALE;
        f[i++] = flip * w.omega / TURN_SCALE;
        f[i++] = Math.min(w.ballsHeld, FULL) / FULL;
        f[i++] = w.hiveUp;
        f[i++] = Math.max(0, w.timeLeftS) / MATCH_S;

        List<double[]> balls = new ArrayList<>();
        for (double[] ball : w.balls) {
            if (Math.hypot(ball[0], ball[1]) < BALL_RANGE_IN) {
                balls.add(ball);
            }
        }
        balls.sort(Comparator.comparingDouble(o -> Math.hypot(o[0], o[1])));
        for (int k = 0; k < MAX_BALLS; k++) {
            if (k < balls.size()) {
                double[] ball = balls.get(k);
                f[i++] = ball[0] / RANGE_SCALE;
                f[i++] = flip * ball[1] / RANGE_SCALE; // a mirror swaps left and right
                f[i++] = ball[2];
                f[i++] = 1;
            } else {
                i += PER_BALL;
            }
        }

        List<double[]> robots = new ArrayList<>(w.robots);
        robots.sort(Comparator.comparingDouble(o -> Math.hypot(o[0] - w.x, o[1] - w.y)));
        for (int k = 0; k < MAX_ROBOTS; k++) {
            if (k < robots.size()) {
                double[] r = robots.get(k);
                f[i++] = (mirrorX(r[0], b) - x) / RANGE_SCALE;
                f[i++] = (r[1] - w.y) / RANGE_SCALE;
                f[i++] = flip * r[2] / SPEED_SCALE;
                f[i++] = r[3] / SPEED_SCALE;
                f[i++] = 1;
            } else {
                i += PER_ROBOT;
            }
        }
        f[i] = w.rampDown ? 1 : 0;
        return f;
    }
}
