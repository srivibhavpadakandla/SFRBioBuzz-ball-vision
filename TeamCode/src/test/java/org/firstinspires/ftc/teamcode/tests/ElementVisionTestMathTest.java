package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ElementVisionTestMathTest {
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
}
