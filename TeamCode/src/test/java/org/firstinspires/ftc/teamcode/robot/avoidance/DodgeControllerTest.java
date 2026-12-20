package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class DodgeControllerTest {
    private static final double TOUCHING = AvoidanceConfig.OUR_HALF_LENGTH_IN + AvoidanceConfig.OTHER_RADIUS_IN;
    private static final List<double[]> NO_STRUCTURES = Collections.emptyList();

    private static List<double[]> robot(double x, double y, double vx, double vy) {
        return Collections.singletonList(new double[] {x, y, vx, vy});
    }

    @Test
    public void aStillRobotFarAwayIsNoThreat() {
        assertNull(DodgeController.mostUrgentThreat(72, 72, 0, robot(72 + TOUCHING + 30, 72, 0, 0)));
    }

    @Test
    public void aRobotDrivingAtUsFastIsAThreat() {
        // 20 in gap, coming at 30 in/s: contact in under a second.
        assertNotNull(DodgeController.mostUrgentThreat(72, 72, 0, robot(72 + TOUCHING + 20, 72, -30, 0)));
    }

    @Test
    public void aRobotDrivingAwayIsNoThreat() {
        assertNull(DodgeController.mostUrgentThreat(72, 72, 0, robot(72 + TOUCHING + 10, 72, 30, 0)));
    }

    @Test
    public void aRobotRightNextToUsIsAThreatEvenWhenStill() {
        assertNotNull(DodgeController.mostUrgentThreat(72, 72, 0, robot(72 + TOUCHING + 2, 72, 0, 0)));
    }

    @Test
    public void theDodgeSpotIsAwayFromTheRobotAndKeepsClear() {
        double[] threat = {72 + TOUCHING + 2, 72, -30, 0};
        double[] spot = DodgeController.escapePoint(72, 72, 0, Double.NaN, Double.NaN, threat,
                Collections.singletonList(threat), NO_STRUCTURES);

        assertNotNull(spot);
        assertTrue("moves away from the robot", spot[0] < 72);
        assertEquals(AvoidanceConfig.DODGE_STEP_IN, Math.hypot(spot[0] - 72, spot[1] - 72), 1e-6);
    }

    @Test
    public void theDodgeSpotLeansTowardTheGoal() {
        // Robot stopped right next to us on the +x side. Goal is up (+y): the spot should go up, not down.
        // (One rushing in fast leaves only straight back: there is no room to lean then.)
        double[] threat = {72 + TOUCHING + 2, 72, 0, 0};
        double[] spot = DodgeController.escapePoint(72, 72, 0, 72, 130, threat,
                Collections.singletonList(threat), NO_STRUCTURES);

        assertNotNull(spot);
        assertTrue("leans toward the goal", spot[1] > 72);
    }

    @Test
    public void theDodgeSpotStaysOnTheField() {
        // Against the left wall, robot pressing in from the right: it must slide along the wall instead.
        double[] threat = {20 + TOUCHING + 2, 72, 0, 0};
        double[] spot = DodgeController.escapePoint(20, 72, 0, Double.NaN, Double.NaN, threat,
                Collections.singletonList(threat), NO_STRUCTURES);

        assertNotNull(spot);
        assertTrue(spot[0] >= AvoidanceConfig.OUR_HALF_LENGTH_IN);
        assertTrue("slides along the wall", Math.abs(spot[1] - 72) > 10);
    }

    @Test
    public void pinnedWithNowhereToGoItDoesNotDodge() {
        // Wall behind, robot coming hard from in front: every step is off the field or into its way.
        double[] threat = {20 + TOUCHING + 2, 72, -40, 0};
        assertNull(DodgeController.escapePoint(20, 72, 0, Double.NaN, Double.NaN, threat,
                Collections.singletonList(threat), NO_STRUCTURES));
    }

    @Test
    public void ourSizeTurnsWithUs() {
        assertEquals(AvoidanceConfig.OUR_HALF_LENGTH_IN, DodgeController.halfSizeX(0), 1e-9);
        double turned = DodgeController.halfSizeX(Math.PI / 4);
        assertEquals((AvoidanceConfig.OUR_HALF_LENGTH_IN + AvoidanceConfig.OUR_HALF_WIDTH_IN) / Math.sqrt(2), turned, 1e-9);
    }

    @Test
    public void itDodgesThenCarriesOnToTheGoal() {
        DodgeController dodge = new DodgeController(NO_STRUCTURES);
        List<double[]> incoming = robot(72 + TOUCHING + 2, 72, -30, 0);

        assertEquals(DodgeController.Action.DODGE, dodge.step(72, 72, 0, 130, 72, incoming, null, 0));
        double[] spot = dodge.escapePoint();
        assertEquals(DodgeController.Action.CONTINUE, dodge.step(72, 72, 0, 130, 72, incoming, null, 0.2));

        // Reached the spot and the other robot has gone past: carry on.
        List<double[]> gone = robot(30, 20, -30, 0);
        assertEquals(DodgeController.Action.RESUME, dodge.step(spot[0], spot[1], 0, 130, 72, gone, null, 0.6));
        assertEquals(DodgeController.Action.CONTINUE, dodge.step(spot[0], spot[1], 0, 130, 72, gone, null, 0.7));
    }

    @Test
    public void aDodgeThatNeverArrivesStillEnds() {
        DodgeController dodge = new DodgeController(NO_STRUCTURES);
        List<double[]> incoming = robot(72 + TOUCHING + 2, 72, -30, 0);
        dodge.step(72, 72, 0, 130, 72, incoming, null, 0);

        DodgeController.Action after = dodge.step(72, 72, 0, 130, 72, Collections.<double[]>emptyList(), null,
                AvoidanceConfig.DODGE_TIMEOUT_S + 0.1);

        assertEquals(DodgeController.Action.RESUME, after);
    }

    @Test
    public void itCannotBeHerdedForever() {
        DodgeController dodge = new DodgeController(NO_STRUCTURES);
        double t = 0;
        int dodges = 0;
        DodgeController.Action last = null;
        for (int i = 0; i < 10; i++) {
            // The other robot keeps pushing in right next to us.
            last = dodge.step(72, 72, 0, 130, 72, robot(72 + TOUCHING + 2, 72, -30, 0), null, t);
            if (last == DodgeController.Action.DODGE) {
                dodges++;
            }
            if (last == DodgeController.Action.RESUME) {
                break;
            }
            t += AvoidanceConfig.DODGE_TIMEOUT_S + 0.1;
        }
        assertEquals(DodgeController.Action.RESUME, last);
        assertEquals(AvoidanceConfig.MAX_DODGES_IN_A_ROW, dodges);
        // Right after giving up it carries on, instead of dodging again at once.
        assertEquals(DodgeController.Action.CONTINUE,
                dodge.step(72, 72, 0, 130, 72, robot(72 + TOUCHING + 2, 72, -30, 0), null, t + 0.1));
    }

    @Test
    public void aRobotStandingOnThePathMeansReplan() {
        DodgeController dodge = new DodgeController(NO_STRUCTURES);
        List<double[]> path = Arrays.asList(new double[] {20, 72}, new double[] {120, 72});

        DodgeController.Action a = dodge.step(20, 72, 0, 120, 72, robot(70, 74, 0, 0), path, 0);

        assertEquals(DodgeController.Action.REPLAN, a);
    }

    @Test
    public void theTrackerMeasuresHowFastARobotMoves() {
        ObstacleTracker tracker = new ObstacleTracker();
        for (int i = 0; i <= 10; i++) {
            double t = i * 0.05;
            tracker.update(Collections.singletonList(new double[] {100 - 20 * t, 72}), t);
        }
        double vx = tracker.confirmed().get(0)[2];

        assertTrue("moving toward -x, got " + vx, vx < -10);
    }
}
