package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BallCollectAndShootTestMathTest {
    @Test
    public void shootsWhenAIsHeldWithABallInsideAndPedroIsNotDriving() {
        assertTrue(BallCollectAndShootTest.shouldShoot(true, 1, false));
        assertTrue(BallCollectAndShootTest.shouldShoot(true, 4, false));
    }

    @Test
    public void neverShootsOnceAIsLetGo() {
        assertFalse(BallCollectAndShootTest.shouldShoot(false, 3, false));
    }

    @Test
    public void doesNotShootWithNothingInside() {
        assertFalse(BallCollectAndShootTest.shouldShoot(true, 0, false));
        assertFalse(BallCollectAndShootTest.shouldShoot(true, -1, false)); // the count can dip under zero
    }

    @Test
    public void countsItselfEmptyOnlyAfterFeedingLongEnoughToShootFour() {
        assertFalse(BallCollectAndShootTest.isSurelyEmpty(1.7));
        assertTrue(BallCollectAndShootTest.isSurelyEmpty(2.1));
    }

    @Test
    public void givesUpOnAShooterThatNeverGetsReady() {
        assertFalse(BallCollectAndShootTest.hasWaitedTooLong(3.9));
        assertTrue(BallCollectAndShootTest.hasWaitedTooLong(4.1));
    }

    @Test
    public void doesNotShootWhileDrivingToABall() {
        assertFalse(BallCollectAndShootTest.shouldShoot(true, 2, true));
    }
}
