package org.firstinspires.ftc.teamcode.robot.fsd;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Everything the self-driving code knows at one moment: our pose and speed, what we hold, the
 * hive, the balls and robots the cameras see, and the time left. Built fresh every loop.
 */
public final class WorldState {
    public final boolean blue;
    public final double timeLeftS;
    /** Field pose, inches and radians. */
    public final double x, y, heading;
    /** Field velocity, inches per second and radians per second. */
    public final double vx, vy, omega;
    public final int ballsHeld;
    /** +1 when the park-side cell of our hive is up, -1 when the garden side is, 0 unknown. */
    public final int hiveUp;
    /** Balls seen, robot frame: {forward, left, isNectar}. */
    public final List<double[]> balls;
    /** Other robots, field frame: {x, y, vx, vy}. */
    public final List<double[]> robots;
    /** True while the flower intake ramp is commanded down. */
    public final boolean rampDown;

    public WorldState(boolean blue, double timeLeftS, double x, double y, double heading,
                      double vx, double vy, double omega, int ballsHeld, int hiveUp,
                      List<double[]> balls, List<double[]> robots) {
        this(blue, timeLeftS, x, y, heading, vx, vy, omega, ballsHeld, hiveUp, balls, robots, false);
    }

    public WorldState(boolean blue, double timeLeftS, double x, double y, double heading,
                      double vx, double vy, double omega, int ballsHeld, int hiveUp,
                      List<double[]> balls, List<double[]> robots, boolean rampDown) {
        this.blue = blue;
        this.timeLeftS = timeLeftS;
        this.x = x;
        this.y = y;
        this.heading = heading;
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
        this.ballsHeld = ballsHeld;
        this.hiveUp = hiveUp;
        this.balls = Collections.unmodifiableList(new ArrayList<>(balls));
        this.robots = Collections.unmodifiableList(new ArrayList<>(robots));
        this.rampDown = rampDown;
    }

    /** A ball seen by the camera, turned into field inches: {x, y}. */
    public double[] ballOnField(double[] ball) {
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        return new double[] {x + ball[0] * c - ball[1] * s, y + ball[0] * s + ball[1] * c};
    }

    /** The nearest ball on the field, or null when none is seen. */
    public double[] nearestBallOnField() {
        double[] best = null;
        double bestDist = Double.MAX_VALUE;
        for (double[] b : balls) {
            double d = Math.hypot(b[0], b[1]);
            if (d < bestDist) {
                bestDist = d;
                best = ballOnField(b);
            }
        }
        return best;
    }
}
