package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ElementVisionTestMathTest {
    @Test
    public void aBallStraightAheadIsAlongTheHeading() {
        double[] spot = ElementVisionTest.spotAhead(72, 72, Math.toRadians(90), 0, 30);

        assertEquals(72, spot[0], 1e-9);
        assertEquals(102, spot[1], 1e-9);
        assertEquals(90, Math.toDegrees(spot[2]), 1e-9);
    }

    @Test
    public void aBallToTheRightIsClockwiseOfTheHeading() {
        // Facing +y, the robot's right is +x
        double[] spot = ElementVisionTest.spotAhead(72, 72, Math.toRadians(90), 90, 30);

        assertEquals(102, spot[0], 1e-9);
        assertEquals(72, spot[1], 1e-9);
        assertEquals(0, Math.toDegrees(spot[2]), 1e-9);
    }
}
