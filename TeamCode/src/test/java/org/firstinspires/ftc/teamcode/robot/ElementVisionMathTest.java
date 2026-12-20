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

    @Test
    public void nectarInTheWayIsAvoided() {
        // straight ahead 40 in; nectar 20 in ahead, 2 deg off: in the way. Far to the side: not.
        org.junit.Assert.assertTrue(ElementVision.isInTheWay(0, 40, 2, 20));
        org.junit.Assert.assertFalse(ElementVision.isInTheWay(0, 40, 40, 20));
        // nectar behind the pollen, well past it: not in the way
        org.junit.Assert.assertFalse(ElementVision.isInTheWay(0, 20, 0, 60));
        java.util.List<double[]> pollen = new java.util.ArrayList<>();
        pollen.add(new double[] {0, 30, 0, 0});    // nearest, but blocked
        pollen.add(new double[] {-30, 45, 0, 1});  // farther, clear
        java.util.List<double[]> nectar = new java.util.ArrayList<>();
        nectar.add(new double[] {0, 25});
        org.junit.Assert.assertEquals(1, ElementVision.nearestClear(pollen, nectar)[3], 0);
        org.junit.Assert.assertEquals(0, ElementVision.nearestClear(pollen, new java.util.ArrayList<>())[3], 0);
        nectar.add(new double[] {-30, 20});
        org.junit.Assert.assertNull(ElementVision.nearestClear(pollen, nectar));
    }
}
