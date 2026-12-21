package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PositionHistoryTest {
    @Test
    public void emptyHistoryIsNaN() {
        assertTrue(Double.isNaN(new PositionHistory().at(1)));
    }

    @Test
    public void readsBetweenSamplesInAStraightLine() {
        PositionHistory h = new PositionHistory();
        h.record(1.00, 100);
        h.record(1.02, 120);
        h.record(1.04, 160);
        assertEquals(110, h.at(1.01), 1e-9);
        assertEquals(140, h.at(1.03), 1e-9);
        assertEquals(120, h.at(1.02), 1e-9);
    }

    @Test
    public void outsideTheSamplesUsesTheNearestEnd() {
        PositionHistory h = new PositionHistory();
        h.record(1.00, 100);
        h.record(1.02, 120);
        assertEquals(120, h.at(5), 1e-9);
        assertEquals(100, h.at(0), 1e-9);
    }

    @Test
    public void keepsOnlyTheNewestSamples() {
        PositionHistory h = new PositionHistory();
        for (int i = 0; i < 200; i++) {
            h.record(i, i * 10);
        }
        assertEquals(1985, h.at(198.5), 1e-9);
        assertEquals(1990, h.at(199.5), 1e-9); // after the newest: the newest
        assertEquals(1500, h.at(150), 1e-9);
        // older than the 64 kept: the oldest kept one
        assertEquals(1360, h.at(3), 1e-9);
    }
}
