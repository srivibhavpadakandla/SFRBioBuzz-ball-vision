package org.firstinspires.ftc.teamcode.robot.fsd;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.junit.Test;

public class MatchClockTest {
    @Test
    public void waitsUntilStart() {
        MatchClock clock = new MatchClock();
        assertFalse(clock.started());
        assertEquals(MatchClock.Phase.WAITING, clock.phase(50));
        assertEquals(120, clock.timeLeft(50), 1e-9);
    }

    @Test
    public void countsFromStartNotFromInit() {
        MatchClock clock = new MatchClock();
        clock.start(7.5); // START pressed 7.5 s after the time source began
        assertEquals(120, clock.timeLeft(7.5), 1e-9);
        assertEquals(100, clock.timeLeft(27.5), 1e-9);
    }

    @Test
    public void phasesFollowTheManual() {
        MatchClock clock = new MatchClock();
        clock.start(0);
        assertEquals(MatchClock.Phase.TELEOP, clock.phase(0));
        assertEquals(MatchClock.Phase.TELEOP, clock.phase(59.9));
        assertEquals(MatchClock.Phase.ENDGAME, clock.phase(60));
        assertEquals(MatchClock.Phase.ENDGAME, clock.phase(109.9));
        assertEquals(MatchClock.Phase.PARK, clock.phase(110));
        assertEquals(MatchClock.Phase.OVER, clock.phase(120));
        assertEquals(0, clock.timeLeft(130), 1e-9);
    }

    @Test
    public void describesTimeLeft() {
        MatchClock clock = new MatchClock();
        clock.start(0);
        assertEquals("1:05 left, TELEOP", clock.describe(55));
        assertEquals("0:10 left, PARK", clock.describe(110));
    }
}
