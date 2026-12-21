package org.firstinspires.ftc.teamcode.robot;

/**
 * The last few turret positions with their times, so a camera frame taken a few milliseconds ago is
 * matched with where the turret was when the picture was taken, not where it is now.
 */
public class PositionHistory {
    private static final int SIZE = 64;
    private final double[] times = new double[SIZE];
    private final double[] positions = new double[SIZE];
    private int count = 0;
    private int next = 0;

    public void record(double timeSeconds, double position) {
        times[next] = timeSeconds;
        positions[next] = position;
        next = (next + 1) % SIZE;
        count = Math.min(count + 1, SIZE);
    }

    /**
     * Position at a past time, straight-line between the two samples around it. Before the oldest
     * sample: the oldest; after the newest: the newest. NaN if nothing recorded.
     */
    public double at(double timeSeconds) {
        if (count == 0) {
            return Double.NaN;
        }
        int newest = (next - 1 + SIZE) % SIZE;
        if (timeSeconds >= times[newest]) {
            return positions[newest];
        }
        int later = newest;
        for (int i = 1; i < count; i++) {
            int earlier = (newest - i + SIZE) % SIZE;
            if (times[earlier] <= timeSeconds) {
                double span = times[later] - times[earlier];
                if (span <= 0) {
                    return positions[later];
                }
                double f = (timeSeconds - times[earlier]) / span;
                return positions[earlier] + f * (positions[later] - positions[earlier]);
            }
            later = earlier;
        }
        return positions[later];
    }
}
