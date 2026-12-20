package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShotTimingTest {
    private static final double MAX_MS = 1700;
    private static final double MIN_FEED_MS = 800;

    @Test
    public void keepsFeedingWhenCounterReadsEmptyTooSoon() {
        assertFalse(ShotTiming.isDone(400, 300, 0, MAX_MS, MIN_FEED_MS));
    }

    @Test
    public void stopsWhenEmptyAfterMinimumFeed() {
        assertTrue(ShotTiming.isDone(1000, 850, 0, MAX_MS, MIN_FEED_MS));
    }

    @Test
    public void keepsGoingWhileBallsRemain() {
        assertFalse(ShotTiming.isDone(1200, 1100, 2, MAX_MS, MIN_FEED_MS));
    }

    @Test
    public void alwaysStopsAtTheTimeLimit() {
        assertTrue(ShotTiming.isDone(1700, 0, 3, MAX_MS, MIN_FEED_MS));
    }

    @Test
    public void neverReadyWaitsForTheTimeLimit() {
        assertFalse(ShotTiming.isDone(1600, 0, 0, MAX_MS, MIN_FEED_MS));
    }

    @Test
    public void timelineKeepsTheLastLines() {
        AutoTimeline timeline = new AutoTimeline();
        timeline.mark("a", 1.0, 4);
        timeline.mark("b", 2.5, 0);
        timeline.mark("c", 9.0, 4);
        assertEquals(3, timeline.lines().size());
        assertEquals(2, timeline.last(2).size());
        assertTrue(timeline.last(2).get(0).contains("b"));
        assertTrue(timeline.last(5).get(0).contains("a"));
    }
}
