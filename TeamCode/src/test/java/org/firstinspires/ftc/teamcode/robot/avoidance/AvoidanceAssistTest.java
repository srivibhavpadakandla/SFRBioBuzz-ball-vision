package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Collections;
import java.util.List;

public class AvoidanceAssistTest {
    private static final double EPS = 1e-6;
    // Centre-to-centre distance at which the bodies touch.
    private static final double TOUCHING = AvoidanceConfig.OUR_HALF_LENGTH_IN + AvoidanceConfig.OTHER_RADIUS_IN;

    private static List<double[]> robotAt(double x, double y) {
        return Collections.singletonList(new double[] {x, y});
    }

    @Test
    public void withNoRobotsThePushIsUnchanged() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(0.8, -0.3, 72, 72, 0, Collections.<double[]>emptyList());

        assertEquals(0.8, r.forward, EPS);
        assertEquals(-0.3, r.left, EPS);
        assertEquals(0, r.blockedShare, EPS);
    }

    @Test
    public void aFarRobotIsIgnored() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0, 72, 72, 0,
                robotAt(72 + TOUCHING + AvoidanceConfig.SLOW_START_GAP_IN + 5, 72));

        assertEquals(1, r.forward, EPS);
    }

    @Test
    public void drivingStraightAtATouchingRobotStops() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0, 72, 72, 0, robotAt(72 + TOUCHING, 72));

        assertEquals(0, r.forward, EPS);
        assertEquals(0, r.left, EPS);
        assertEquals(1, r.blockedShare, EPS);
    }

    @Test
    public void halfwayIntoTheSlowZoneKeepsAboutHalfThePush() {
        double gap = (AvoidanceConfig.SLOW_START_GAP_IN + AvoidanceConfig.STOP_GAP_IN) / 2;
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0, 72, 72, 0, robotAt(72 + TOUCHING + gap, 72));

        assertEquals(0.5, r.forward, EPS);
    }

    @Test
    public void backingAwayIsNeverSlowed() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(-1, 0, 72, 72, 0, robotAt(72 + TOUCHING, 72));

        assertEquals(-1, r.forward, EPS);
        assertEquals(0, r.blockedShare, EPS);
    }

    @Test
    public void strafingPastIsNotSlowed() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(0, 1, 72, 72, 0, robotAt(72 + TOUCHING, 72));

        assertEquals(1, r.left, EPS);
    }

    @Test
    public void leaningLeftIntoARobotSlidesLeftAroundIt() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0.3, 72, 72, 0, robotAt(72 + TOUCHING, 72));

        assertEquals(0, r.forward, EPS);
        assertTrue("slides left", r.left > 0.3);
        assertTrue("never faster than asked", Math.hypot(r.forward, r.left) <= Math.hypot(1, 0.3) + EPS);
    }

    @Test
    public void headingIsUsedToFindWhereTheRobotIs() {
        // Facing +y (90 deg) with a robot at +y: it is straight ahead.
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0, 72, 72, Math.PI / 2, robotAt(72, 72 + TOUCHING));

        assertEquals(0, r.forward, EPS);
    }

    @Test
    public void aRobotBehindDoesNotStopDrivingForward() {
        AvoidanceAssist.Result r = AvoidanceAssist.filter(1, 0, 72, 72, 0, robotAt(72 - TOUCHING, 72));

        assertEquals(1, r.forward, EPS);
    }
}
