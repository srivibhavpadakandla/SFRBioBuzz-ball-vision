package org.firstinspires.ftc.teamcode.robot.avoidance;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

/** Sightings to field spots, the tracker, the sign shape test, and planning around robots. */
public class AvoidanceMappingTest {
    private static final double EPS = 1e-6;

    private static List<double[]> one(double x, double y) {
        return Collections.singletonList(new double[] {x, y});
    }

    @Test
    public void aSightingStraightAheadLandsAheadOfTheCamera() {
        double[] p = new RobotSighting(0, 30).toField(72, 72, 0, 10, 0, 0);

        assertEquals(112, p[0], EPS);
        assertEquals(72, p[1], EPS);
    }

    @Test
    public void aSightingToTheLeftWhileFacingUpLandsAtSmallerX() {
        double[] p = new RobotSighting(Math.PI / 2, 20).toField(72, 72, Math.PI / 2, 0, 0, 0);

        assertEquals(52, p[0], EPS);
        assertEquals(72, p[1], EPS);
    }

    @Test
    public void aSignRightOfCentreHasARightwardBearing() {
        RobotSighting s = SignRobotDetector.fromPixels(AvoidanceConfig.IMAGE_WIDTH_PX * 0.75, 40, 500);

        assertTrue(s.bearingRad < 0);
    }

    @Test
    public void aSignTwiceAsWideIsHalfAsFar() {
        RobotSighting near = SignRobotDetector.fromPixels(AvoidanceConfig.IMAGE_WIDTH_PX / 2.0, 80, 500);
        RobotSighting far = SignRobotDetector.fromPixels(AvoidanceConfig.IMAGE_WIDTH_PX / 2.0, 40, 500);

        assertEquals(far.rangeIn / 2, near.rangeIn, EPS);
        assertEquals(AvoidanceConfig.SIGN_WIDTH_IN * 500 / 40, far.rangeIn, EPS);
    }

    @Test
    public void ballsAndTapeAreNotSigns() {
        assertTrue("sign", SignRobotDetector.looksLikeSign(2000, 2.6, 0.65, 0.9));
        assertFalse("ball", SignRobotDetector.looksLikeSign(2000, 1.05, 0.9, 0.78));
        assertFalse("floor tape", SignRobotDetector.looksLikeSign(2000, 12, 0.3, 0.9));
        assertFalse("speck", SignRobotDetector.looksLikeSign(20, 2.6, 0.65, 0.9));
    }

    @Test
    public void oneSightingIsNotEnough() {
        ObstacleTracker tracker = new ObstacleTracker();

        tracker.update(one(100, 72), 0);

        assertTrue(tracker.confirmed().isEmpty());
    }

    @Test
    public void twoNearbySightingsMakeOneRobot() {
        ObstacleTracker tracker = new ObstacleTracker();

        tracker.update(one(100, 72), 0);
        tracker.update(one(102, 72), 0.05);

        assertEquals(1, tracker.confirmed().size());
        assertEquals(101, tracker.confirmed().get(0)[0], EPS);
    }

    @Test
    public void aRobotNotSeenForAWhileIsForgotten() {
        ObstacleTracker tracker = new ObstacleTracker();
        tracker.update(one(100, 72), 0);
        tracker.update(one(100, 72), 0.05);

        tracker.update(new ArrayList<double[]>(), 0.05 + AvoidanceConfig.FORGET_AFTER_S + 0.01);

        assertTrue(tracker.confirmed().isEmpty());
    }

    @Test
    public void sightingsOffTheFieldOrInsideAStructureAreDropped() {
        List<double[]> structures = Collections.singletonList(new double[] {46, 50, 48.6, 91.4});
        ObstacleTracker tracker = new ObstacleTracker(structures);

        for (double t = 0; t < 0.3; t += 0.05) {
            tracker.update(Arrays.asList(new double[] {150, 72}, new double[] {47, 70}, new double[] {1, 72}), t);
        }

        assertTrue(tracker.confirmed().isEmpty());
    }

    @Test
    public void aPathPassingARobotIsBlockedAndOneClearOfItIsNot() {
        List<double[]> path = Arrays.asList(new double[] {20, 20}, new double[] {120, 20});

        assertTrue(PathGuard.isBlocked(20, 20, path, one(70, 25)));
        assertFalse(PathGuard.isBlocked(20, 20, path, one(70, 60)));
    }

    @Test
    public void bassPlansAroundARobotOnTheStraightLine() {
        Configuration configuration = new Configuration(11.5, new Bounds(new Node2D(0, 0), 141.5, 141.5));
        PathGuard guard = new PathGuard(configuration);
        BassPlanner planner = new BassPlanner(configuration);
        Node2D from = new Node2D(20, 20);
        Node2D to = new Node2D(120, 20);
        List<double[]> robot = one(70, 22);

        guard.setRobots(robot);
        planner.findPath(from, to, 0);
        List<double[]> points = new ArrayList<>();
        for (Node2D n : planner.getResultList()) {
            points.add(new double[] {n.x, n.y});
        }

        assertTrue("found a path", points.size() >= 2);
        double closest = Double.POSITIVE_INFINITY;
        for (int i = 1; i < points.size(); i++) {
            closest = Math.min(closest, PathGuard.distToSegment(70, 22,
                    points.get(i - 1)[0], points.get(i - 1)[1], points.get(i)[0], points.get(i)[1]));
        }
        assertTrue("path keeps clear of the robot, closest " + closest,
                closest >= AvoidanceConfig.OTHER_RADIUS_IN + AvoidanceConfig.OUR_RADIUS_IN - 1);
    }

    @Test
    public void clearingRobotsKeepsTheFieldObstacles() {
        Configuration configuration = new Configuration(11.5, new Bounds(new Node2D(0, 0), 141.5, 141.5));
        int fieldCount = configuration.obstacles.size();
        PathGuard guard = new PathGuard(configuration);

        guard.setRobots(one(70, 22));
        assertEquals(fieldCount + 1, configuration.obstacles.size());
        guard.setRobots(new ArrayList<double[]>());
        assertEquals(fieldCount, configuration.obstacles.size());
    }
}
