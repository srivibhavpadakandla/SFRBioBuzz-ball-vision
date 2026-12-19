package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ElementVisionTestMathTest {
    private static final double CAMERA = ElementVisionTest.CAMERA_FORWARD_INCHES;
    private static final double SHORTER_BY = ElementVisionTest.INTAKE_FORWARD_INCHES - ElementVisionTest.DRIVE_PAST_INCHES;

    @Test
    public void aBallStraightAheadPutsTheIntakeJustPastIt() {
        // Facing +y at (72, 72), a ball 20 in from the camera is 20 in plus the camera's offset from the centre
        double[] spot = ElementVisionTest.pickupSpot(72, 72, Math.toRadians(90), 0, 20);

        assertEquals(72, spot[0], 1e-9);
        assertEquals(72 + CAMERA + 20 - SHORTER_BY, spot[1], 1e-9);
        assertEquals(90, Math.toDegrees(spot[2]), 1e-9);
    }

    @Test
    public void aBallToTheRightTurnsTheRobotClockwise() {
        // Facing +x at the origin, a ball 10 in ahead of the camera and 45 degrees right is at (CAMERA + 10, -10)
        double[] spot = ElementVisionTest.pickupSpot(0, 0, 0, 45, 10);

        double toBall = Math.hypot(CAMERA + 10, 10);
        double travel = toBall - SHORTER_BY;
        assertEquals(travel * (CAMERA + 10) / toBall, spot[0], 1e-9);
        assertEquals(travel * -10 / toBall, spot[1], 1e-9);
        assertEquals(Math.toDegrees(Math.atan2(-10, CAMERA + 10)), Math.toDegrees(spot[2]), 1e-9);
        assertTrue(spot[2] < 0);
    }

    @Test
    public void theDistanceIsHowFarAheadNotHowFarAlongTheAngle() {
        // Facing +y, a ball 20 in ahead of the camera and 30 degrees left is 20 x tan(30) to the left
        double[] spot = ElementVisionTest.pickupSpot(72, 72, Math.toRadians(90), -30, 20);

        double left = 20 * Math.tan(Math.toRadians(30));
        double toBall = Math.hypot(CAMERA + 20, left);
        assertEquals(72 - (toBall - SHORTER_BY) * left / toBall, spot[0], 1e-9);
        assertEquals(72 + (toBall - SHORTER_BY) * (CAMERA + 20) / toBall, spot[1], 1e-9);
    }

    @Test
    public void aBallAlreadyAtTheIntakeNeverDrivesBackwards() {
        // A ball inside the robot's own outline would give a negative distance to drive
        double[] spot = ElementVisionTest.pickupSpot(0, 0, 0, 0, -CAMERA);

        assertEquals(0, spot[0], 1e-9);
        assertEquals(0, spot[1], 1e-9);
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
