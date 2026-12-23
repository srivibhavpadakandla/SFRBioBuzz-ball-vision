package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class SearchTurnTest {
    private final SearchTurn turn = new SearchTurn();
    private double headingDegrees = 170; // so that it passes the jump from 180 to -180 on the way

    @Test
    public void isAllRoundAfterAFullTurn() {
        turnBy(355);
        assertFalse(turn.isAllRound());

        turnBy(10);
        assertTrue(turn.isAllRound());
    }

    @Test
    public void turningBackDoesNotCountAsFurtherRound() {
        turnBy(200);
        turnBy(-80);
        turnBy(200);
        assertFalse("320 degrees round, though it turned 480", turn.isAllRound());

        turnBy(45);
        assertTrue(turn.isAllRound());
    }

    @Test
    public void startsAfreshAfterAReset() {
        turnBy(300);

        turn.reset();
        assertFalse(turn.hasStarted());
        headingDegrees = 20; // it has been somewhere else since
        turnBy(100);

        assertTrue(turn.hasStarted());
        assertFalse(turn.isAllRound());
    }

    @Test
    public void turnsNoFasterThanTheCameraCanFollow() {
        assertEquals("the picture is from just now", SearchTurn.POWER, SearchTurn.power(5), 1e-9);
        assertTrue("falling behind", SearchTurn.power(14) < 0.6 * SearchTurn.POWER);
        assertEquals("any further, and a ball could be missed before the next picture", 0, SearchTurn.power(18), 1e-9);
        assertEquals(0, SearchTurn.power(90), 1e-9);
    }

    private void turnBy(double degrees) {
        turn.update(Math.toRadians(headingDegrees));
        int steps = (int) Math.ceil(Math.abs(degrees) / 5);
        for (int i = 0; i < steps; i++) {
            headingDegrees += degrees / steps;
            turn.update(Math.toRadians(Math.IEEEremainder(headingDegrees, 360)));
        }
    }
}
