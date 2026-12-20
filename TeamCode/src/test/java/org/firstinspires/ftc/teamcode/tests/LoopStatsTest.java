package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LoopStatsTest {
    @Test
    public void reportsAverageP95AndWorst() {
        LoopStats s = new LoopStats(100);
        for (int i = 1; i <= 100; i++) {
            s.add(i);
        }
        assertEquals(50.5, s.average(), 1e-9);
        assertEquals(95, s.p95(), 1e-9);
        assertEquals(100, s.worst(), 1e-9);
    }

    @Test
    public void keepsOnlyTheLatestLoops() {
        LoopStats s = new LoopStats(3);
        s.add(100);
        s.add(1);
        s.add(1);
        s.add(1);
        assertEquals(1, s.worst(), 1e-9);
        assertEquals(3, s.count());
    }

    @Test
    public void emptyIsZero() {
        assertEquals(0, new LoopStats(5).p95(), 1e-9);
    }
}
