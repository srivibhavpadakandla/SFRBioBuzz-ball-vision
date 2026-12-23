package org.firstinspires.ftc.teamcode.robot.helperClasses;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class CycleTimerTest {
    private static final double TINY = 1e-9;

    @Test
    public void shootingComesBeforeEverythingElse() {
        assertEquals(CycleTimer.SHOOT, CycleTimer.stageFor(true, true, true, true));
        assertEquals(CycleTimer.INTAKE, CycleTimer.stageFor(false, true, true, true));
        assertEquals(CycleTimer.FIND, CycleTimer.stageFor(false, false, true, true));
        assertEquals(CycleTimer.RETURN, CycleTimer.stageFor(false, false, false, true));
        assertEquals(CycleTimer.DRIVE, CycleTimer.stageFor(false, false, false, false));
    }

    @Test
    public void timeGoesToTheStageThatWasRunning() {
        CycleTimer timer = new CycleTimer();

        timer.update(CycleTimer.DRIVE, 10);
        timer.update(CycleTimer.DRIVE, 12);
        timer.update(CycleTimer.SHOOT, 15);
        timer.update(CycleTimer.DRIVE, 16);

        assertEquals(5, timer.seconds(CycleTimer.DRIVE), TINY);
        assertEquals(1, timer.seconds(CycleTimer.SHOOT), TINY);
        assertEquals(0, timer.seconds(CycleTimer.FIND), TINY);
    }

    @Test
    public void namesTheSlowestStage() {
        CycleTimer timer = new CycleTimer();
        assertEquals("none", timer.slowest());

        timer.update(CycleTimer.INTAKE, 0);
        timer.update(CycleTimer.RETURN, 2);
        timer.update(CycleTimer.RETURN, 7);

        assertEquals(CycleTimer.RETURN, timer.slowest());
        assertEquals("find 0.0, drive 0.0, intake 2.0, return 5.0, shoot 0.0 s; slowest: return", timer.summary());
    }

    @Test(expected = IllegalArgumentException.class)
    public void refusesAStageItDoesNotKnow() {
        new CycleTimer().update("nap", 0);
    }
}
