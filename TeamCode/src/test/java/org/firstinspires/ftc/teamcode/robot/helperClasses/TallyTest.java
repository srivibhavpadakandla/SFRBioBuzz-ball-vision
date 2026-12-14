package org.firstinspires.ftc.teamcode.robot.helperClasses;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TallyTest {
    private static Tally of(boolean... results) {
        Tally tally = new Tally();
        for (boolean result : results) {
            tally.add(result);
        }
        return tally;
    }

    @Test
    public void countsAttemptsAndSuccesses() {
        Tally tally = of(true, false, true);

        assertEquals(3, tally.attempts());
        assertEquals(2, tally.successes());
    }

    @Test
    public void aFailureStartsTheStreakAgain() {
        assertEquals(2, of(true, true, false, true, true).streak());
        assertEquals(0, of(true, false).streak());
    }

    @Test
    public void doesNotPassBeforeEnoughAttempts() {
        Tally tally = of(true, true, true, true, true, true, true, true, true);

        assertFalse("9 of 9 is not yet 9 of 10", tally.passes(9, 10));
    }

    @Test
    public void passesOnTheLastAttemptsOnly() {
        Tally tally = of(false, false, false);
        for (int i = 0; i < 8; i++) {
            tally.add(true);
        }
        assertFalse("the last 10 hold 2 misses", tally.passes(9, 10));

        tally.add(true);

        assertTrue("the last 10 hold 1 miss", tally.passes(9, 10));
    }

    @Test
    public void saysWhetherThePassMarkIsMet() {
        assertEquals("1 of 2 (pass mark: 9 of the last 10, not met yet)", of(true, false).text(9, 10));
    }
}
