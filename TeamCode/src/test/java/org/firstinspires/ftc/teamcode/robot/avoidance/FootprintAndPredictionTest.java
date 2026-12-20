package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class FootprintAndPredictionTest {

    @Test
    public void ourSizeStraightAheadIsHalfOurLength() {
        assertEquals(AvoidanceConfig.OUR_HALF_LENGTH_IN, AvoidanceConfig.ourExtentIn(0), 1e-9);
        assertEquals(AvoidanceConfig.OUR_HALF_WIDTH_IN, AvoidanceConfig.ourExtentIn(Math.PI / 2), 1e-9);
    }

    @Test
    public void ourCornerIsTheFarthestPoint() {
        double corner = Math.atan2(AvoidanceConfig.OUR_HALF_WIDTH_IN, AvoidanceConfig.OUR_HALF_LENGTH_IN);
        assertEquals(AvoidanceConfig.ourRadiusIn(), AvoidanceConfig.ourExtentIn(corner), 1e-9);
        assertTrue(AvoidanceConfig.ourExtentIn(0.3) <= AvoidanceConfig.ourRadiusIn() + 1e-9);
    }

    @Test
    public void aStillRobotIsOnlyWhereItIs() {
        List<double[]> out = PathGuard.withPredictions(Collections.singletonList(new double[] {50, 50, 0, 0}));
        assertEquals(1, out.size());
    }

    @Test
    public void aMovingRobotAlsoBlocksWhereItIsGoing() {
        List<double[]> out = PathGuard.withPredictions(Collections.singletonList(new double[] {50, 50, 20, 0}));

        assertEquals(1 + 3, out.size());
        double[] last = out.get(out.size() - 1);
        assertEquals(50 + 20 * AvoidanceConfig.PREDICT_HORIZON_S, last[0], 1e-6);
        assertEquals(50, last[1], 1e-6);
    }

    @Test
    public void predictionsStopAtTheWall() {
        List<double[]> out = PathGuard.withPredictions(Collections.singletonList(new double[] {135, 72, 40, 0}));
        for (double[] p : out) {
            assertTrue(p[0] <= AvoidanceConfig.FIELD_SIZE_IN);
        }
    }

    @Test
    public void aPathCrossingWhereARobotIsHeadingIsBlocked() {
        // Path runs along y = 72. The robot is at y = 40, well clear now, driving up toward it at 24 in/s.
        List<double[]> path = Arrays.asList(new double[] {20, 72}, new double[] {120, 72});
        List<double[]> still = Collections.singletonList(new double[] {70, 40, 0, 0});
        List<double[]> coming = Collections.singletonList(new double[] {70, 40, 0, 24});

        assertFalse(PathGuard.isBlocked(20, 72, path, still));
        assertTrue(PathGuard.isBlocked(20, 72, path, coming));
    }
}
