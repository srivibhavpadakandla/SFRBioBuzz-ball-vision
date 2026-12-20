package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

public class BallDetectionTest {
    @After
    public void restoreResolution() {
        AvoidanceConfig.IMAGE_WIDTH_PX = 640;
    }

    @Test
    public void aRoundBlobIsABall() {
        assertTrue(SignRobotDetector.looksLikeBall(400, 1.1, 0.85));
    }

    @Test
    public void aSignIsNotABall() {
        assertFalse(SignRobotDetector.looksLikeBall(400, 2.6, 0.5));
        // ...and a ball is not a sign.
        assertFalse(SignRobotDetector.looksLikeSign(400, 1.1, 0.85, 0.8));
    }

    @Test
    public void specksAreNotBalls() {
        assertFalse(SignRobotDetector.looksLikeBall(10, 1.0, 0.9));
    }

    @Test
    public void aBallTwiceAsWideIsHalfAsFar() {
        double near = SignRobotDetector.fromPixels(320, 60, 500, AvoidanceConfig.POLLEN_DIAMETER_IN).rangeIn;
        double far = SignRobotDetector.fromPixels(320, 30, 500, AvoidanceConfig.POLLEN_DIAMETER_IN).rangeIn;
        assertEquals(2 * near, far, 1e-6);
        // Straight ahead: 2.8 in * 500 px / 60 px.
        assertEquals(2.8 * 500 / 60, near, 1e-6);
    }

    @Test
    public void areaLimitsScaleWithResolution() {
        AvoidanceConfig.IMAGE_WIDTH_PX = 320;
        // A blob of 100 px at 320 wide covers as much as 400 px would at 640.
        assertEquals(400, SignRobotDetector.areaAt640(100), 1e-9);
    }
}
