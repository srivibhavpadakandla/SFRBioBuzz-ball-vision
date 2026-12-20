package org.firstinspires.ftc.teamcode.auto;

/**
 * When a shooting step in auto is finished.
 *
 * <p>It used to stop the moment the ball counter read 0. The counter misses balls (two going
 * past the beam close together count as one), so the robot could stop feeding with balls still
 * inside. Now an empty count only ends the step after the robot has fed for a minimum time.
 */
public final class ShotTiming {
    private ShotTiming() {
    }

    /**
     * @param elapsedMs time since the step started
     * @param fedMs time spent feeding (turret and flywheel ready), or 0 if never ready
     * @param ballCount what the counter says is inside
     */
    public static boolean isDone(double elapsedMs, double fedMs, int ballCount, double maxMs, double minFeedMs) {
        if (elapsedMs >= maxMs) {
            return true;
        }
        return ballCount <= 0 && fedMs >= minFeedMs;
    }
}
