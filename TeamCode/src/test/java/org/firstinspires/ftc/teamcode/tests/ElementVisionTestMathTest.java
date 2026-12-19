package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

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

    @Test
    public void aBallIsCloseEnoughToPickUpOnlyWhenSeenAndNear() {
        assertTrue(ElementVisionTest.isCloseEnoughToPickUp(true, ElementVisionTest.PICKUP_INCHES));
        assertFalse(ElementVisionTest.isCloseEnoughToPickUp(true, ElementVisionTest.PICKUP_INCHES + 1));
        assertFalse(ElementVisionTest.isCloseEnoughToPickUp(false, 5));
        assertFalse(ElementVisionTest.isCloseEnoughToPickUp(false, Double.NaN)); // no ball gives no distance
    }

    @Test
    public void theIntakeStaysOnForAMomentAfterTheBallGoesOutOfView() {
        // Arrange: a ball was close at 10 s, then went under the camera
        double offSeconds = ElementVisionTest.intakeOffSeconds(0, 10, true);

        // Act: nothing gives a reason to run after that
        double later = ElementVisionTest.intakeOffSeconds(offSeconds, 11, false);

        // Assert: still on at 11 s, off once the keep-on time has passed
        assertEquals(10 + ElementVisionTest.INTAKE_KEEP_ON_SECONDS, later, 1e-9);
        assertTrue(11 < later);
        assertFalse(10 + ElementVisionTest.INTAKE_KEEP_ON_SECONDS + 0.1 < later);
    }

    @Test
    public void theIntakeIsOffAtTheStart() {
        assertFalse(0.0 < ElementVisionTest.intakeOffSeconds(0, 0, false));
    }

    @Test
    public void aSmallTurnLeftIsItsOwnSize() {
        assertEquals(10, ElementVisionTest.headingChangeDegrees(Math.toRadians(80), Math.toRadians(90)), 1e-9);
        assertEquals(-10, ElementVisionTest.headingChangeDegrees(Math.toRadians(90), Math.toRadians(80)), 1e-9);
    }

    @Test
    public void aTurnAcrossTheWrapAroundIsStillSmall() {
        // Headings jump between +180 and -180 degrees; turning from 175 to -175 is 10 degrees, not 350
        assertEquals(10, ElementVisionTest.headingChangeDegrees(Math.toRadians(175), Math.toRadians(-175)), 1e-9);
        assertEquals(-10, ElementVisionTest.headingChangeDegrees(Math.toRadians(-175), Math.toRadians(175)), 1e-9);
        assertEquals(10, ElementVisionTest.headingChangeDegrees(Math.toRadians(355), Math.toRadians(5)), 1e-9);
    }

    @Test
    public void aRobotHeldStillWhilePedroDrivesIsBlocked() {
        // Arrange: moving at 5 s, then stopped by something well short of the end of the path
        double lastMoving = ElementVisionTest.lastMovingSeconds(0, 5, 8, false);
        lastMoving = ElementVisionTest.lastMovingSeconds(lastMoving, 5.5, 0.3, false);

        // Assert: not yet at half a second, blocked once it has lasted longer than the limit
        assertFalse(ElementVisionTest.isBlocked(lastMoving, 5.5));
        assertTrue(ElementVisionTest.isBlocked(lastMoving, 5 + ElementVisionTest.BLOCKED_SECONDS + 0.1));
    }

    @Test
    public void slowingDownAtTheEndOfThePathIsNotBlocked() {
        double lastMoving = ElementVisionTest.lastMovingSeconds(5, 9, 0.1, true);

        assertFalse(ElementVisionTest.isBlocked(lastMoving, 9));
    }
}
