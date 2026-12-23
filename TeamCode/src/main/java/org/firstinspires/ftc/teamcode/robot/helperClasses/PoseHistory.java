package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Iterator;

/**
 * Remembers where the robot has been for the last couple of seconds. The model takes time to run,
 * so a picture has to be matched with where the robot was when it was taken, not where it is now.
 */
public final class PoseHistory {
    private final long keepNanos;
    private final Deque<double[]> poses = new ArrayDeque<>(); // x, y, heading in degrees
    private final Deque<Long> times = new ArrayDeque<>();

    public PoseHistory(double keepSeconds) {
        keepNanos = (long) (keepSeconds * 1e9);
    }

    public void add(long nanos, double x, double y, double headingDegrees) {
        times.addLast(nanos);
        poses.addLast(new double[] {x, y, headingDegrees});
        while (nanos - times.peekFirst() > keepNanos) {
            times.removeFirst();
            poses.removeFirst();
        }
    }

    /** @return {x, y, heading in degrees} at that moment, or null if it isn't covered */
    public double[] at(long nanos) {
        Iterator<double[]> pose = poses.iterator();
        long beforeTime = 0;
        double[] before = null;
        for (long time : times) {
            double[] current = pose.next();
            if (time == nanos) {
                return current.clone();
            }
            if (time > nanos) {
                return before == null ? null
                        : between(before, current, (double) (nanos - beforeTime) / (time - beforeTime));
            }
            before = current;
            beforeTime = time;
        }
        return null;
    }

    private static double[] between(double[] a, double[] b, double part) {
        double turn = Math.IEEEremainder(b[2] - a[2], 360); // the short way round
        return new double[] {a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1]), a[2] + part * turn};
    }
}
