package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Collections;

public class CrashDetectorTest {
    private static final double DT = 0.02; // 50 Hz loop
    private static final double GOAL_X = 130;
    private static final double GOAL_Y = 72;

    /** Drives along +x at the given speeds (in/s), one per loop; returns the first crash. */
    private static CrashDetector.Crash drive(CrashDetector d, double[] speeds, double startT) {
        double x = 20;
        double t = startT;
        for (double v : speeds) {
            x += v * DT;
            t += DT;
            CrashDetector.Crash c = d.update(x, 72, 0, GOAL_X, GOAL_Y, true, t);
            if (c != null) {
                return c;
            }
        }
        return null;
    }

    private static double[] repeat(double v, int n) {
        double[] out = new double[n];
        java.util.Arrays.fill(out, v);
        return out;
    }

    private static double[] concat(double[] a, double[] b) {
        double[] out = new double[a.length + b.length];
        System.arraycopy(a, 0, out, 0, a.length);
        System.arraycopy(b, 0, out, a.length, b.length);
        return out;
    }

    @Test
    public void smoothDrivingIsNotACrash() {
        assertNull(drive(new CrashDetector(), repeat(30, 100), 0));
    }

    @Test
    public void stoppingDeadAtSpeedIsABump() {
        CrashDetector.Crash c = drive(new CrashDetector(), concat(repeat(30, 30), repeat(0, 10)), 0);

        assertNotNull(c);
        assertEquals("bump", c.kind);
        assertEquals(1, c.dirX, 1e-6); // we were going +x, so what we hit is that way
    }

    @Test
    public void gentleBrakingIsNotABump() {
        // 30 in/s down to 10 over half a second: how a path slows down, not a hit.
        double[] speeds = new double[25];
        for (int i = 0; i < speeds.length; i++) {
            speeds[i] = 30 - 20.0 * i / speeds.length;
        }
        assertNull(drive(new CrashDetector(), concat(repeat(30, 30), speeds), 0));
    }

    @Test
    public void beingStuckWhileDrivingIsAStall() {
        // Starts pushed against something: never gets going.
        CrashDetector.Crash c = drive(new CrashDetector(), repeat(0.5, 60), 0);

        assertNotNull(c);
        assertEquals("stall", c.kind);
        assertTrue("toward the goal", c.dirX > 0.99);
    }

    @Test
    public void slowingDownAtTheGoalIsNotACrash() {
        CrashDetector d = new CrashDetector();
        double t = 0;
        for (int i = 0; i < 80; i++) {
            t += DT;
            // Sitting 3 in from the goal, settling.
            assertNull(d.update(GOAL_X - 3, GOAL_Y, 0, GOAL_X, GOAL_Y, true, t));
        }
    }

    @Test
    public void turningInPlaceIsNotAStall() {
        CrashDetector d = new CrashDetector();
        double t = 0;
        for (int i = 0; i < 80; i++) {
            t += DT;
            assertNull(d.update(20, 72, i * Math.toRadians(90) * DT, GOAL_X, GOAL_Y, true, t));
        }
    }

    @Test
    public void notDrivingIsNeverACrash() {
        CrashDetector d = new CrashDetector();
        double t = 0;
        for (int i = 0; i < 80; i++) {
            t += DT;
            assertNull(d.update(20, 72, 0, GOAL_X, GOAL_Y, false, t));
        }
    }

    @Test
    public void oneCrashIsReportedOnce() {
        CrashDetector d = new CrashDetector();
        assertNotNull(drive(d, concat(repeat(30, 30), repeat(0, 5)), 0));
        // Still pressed against it right after: quiet for the cooldown.
        double x = 20 + 30 * 30 * DT;
        double t = 35 * DT;
        for (int i = 0; i < (int) (AvoidanceConfig.CRASH_COOLDOWN_S / DT) - 2; i++) {
            t += DT;
            assertNull(d.update(x, 72, 0, GOAL_X, GOAL_Y, true, t));
        }
    }

    @Test
    public void afterACrashItBacksAwayFromWhatItHit() {
        DodgeController dodge = new DodgeController(Collections.<double[]>emptyList());

        assertTrue(dodge.startBackOff(72, 72, 0, 1, 0, 0));
        double[] spot = dodge.escapePoint();
        assertEquals(72 - AvoidanceConfig.CRASH_BACKOFF_IN, spot[0], 1e-6);
        assertEquals(72, spot[1], 1e-6);
    }

    @Test
    public void withAWallBehindItBacksOffLessOrNotAtAll() {
        DodgeController dodge = new DodgeController(Collections.<double[]>emptyList());
        double againstWall = AvoidanceConfig.OUR_HALF_LENGTH_IN + AvoidanceConfig.FIELD_EDGE_MARGIN_IN;

        boolean moved = dodge.startBackOff(againstWall, 72, 0, 1, 0, 0);

        assertTrue(!moved || dodge.escapePoint()[0] >= againstWall);
    }
}
