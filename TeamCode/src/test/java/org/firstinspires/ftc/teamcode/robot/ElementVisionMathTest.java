package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ElementVisionMathTest {
    private static final double FOCAL = 822.317; // the SDK's number for a Logitech C270 at 640 x 480

    @Test
    public void aBallInTheMiddleOfThePictureIsStraightAhead() {
        assertEquals(0.0, ElementVision.angleDegrees(320, 320, FOCAL), 1e-9);
    }

    @Test
    public void aBallRightOfTheMiddleHasAPositiveAngle() {
        assertEquals(45.0, ElementVision.angleDegrees(320 + FOCAL, 320, FOCAL), 1e-9);
        assertEquals(-45.0, ElementVision.angleDegrees(320 - FOCAL, 320, FOCAL), 1e-9);
    }

    @Test
    public void aBallAsWideAsTheFocalLengthIsOneDiameterAway() {
        assertEquals(2.8, ElementVision.distanceInches(2.8, FOCAL, FOCAL), 1e-9);
    }

    @Test
    public void aBallThatLooksHalfAsBigIsTwiceAsFar() {
        double near = ElementVision.distanceInches(2.8, 64, FOCAL);
        double far = ElementVision.distanceInches(2.8, 32, FOCAL);

        assertEquals(2 * near, far, 1e-9);
        assertEquals(71.95, far, 0.01);
    }

    @Test
    public void aBallAcrossTheRoomIsBelievable() {
        assertTrue(ElementVision.isBelievable(ElementVision.distanceInches(2.8, 32, FOCAL))); // about 72 in
    }

    @Test
    public void aSpeckOrAnEmptyBoxIsNotABall() {
        assertFalse(ElementVision.isBelievable(ElementVision.distanceInches(2.8, 5, FOCAL))); // about 460 in
        assertFalse(ElementVision.isBelievable(ElementVision.distanceInches(2.8, 0, FOCAL))); // infinitely far
        assertFalse(ElementVision.isBelievable(ElementVision.distanceInches(2.8, -3, FOCAL)));
        assertFalse(ElementVision.isBelievable(Double.NaN));
    }

    @Test
    public void aNectarThatLooksAsBigAsAPollenIsFartherAway() {
        double pollen = ElementVision.distanceInches(2.8, 40, FOCAL);
        double nectar = ElementVision.distanceInches(3.6, 40, FOCAL);

        assertEquals(pollen * 3.6 / 2.8, nectar, 1e-9);
    }
}
