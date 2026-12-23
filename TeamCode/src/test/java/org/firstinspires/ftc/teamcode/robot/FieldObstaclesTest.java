package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import bass.BassPlanner;
import bass.geometry.Node2D;

public class FieldObstaclesTest {
    private static final double HALF_SIDE = FieldObstacles.EFFECTIVE_RADIUS / Math.sqrt(2); // 8.07 in

    /** True if any point of the route comes within inches of (x, y). */
    private static boolean passesNear(List<Node2D> route, double x, double y, double inches) {
        for (int i = 0; i + 1 < route.size(); i++) {
            Node2D a = route.get(i);
            Node2D b = route.get(i + 1);
            for (int k = 0; k <= 50; k++) {
                double t = k / 50.0;
                if (Math.hypot(a.x + (b.x - a.x) * t - x, a.y + (b.y - a.y) * t - y) < inches) {
                    return true;
                }
            }
        }
        return false;
    }

    @Test
    public void bassGoesRoundAHiveInsteadOfThroughIt() {
        BassPlanner planner = FieldObstacles.planner(new ArrayList<>());
        planner.findPath(new Node2D(20, 70), new Node2D(72, 70), 0);
        List<Node2D> route = planner.getResultList();
        assertTrue("found a route", route.size() >= 2);
        assertTrue("it turns somewhere", route.size() > 2);
        assertTrue("never through the hive", !passesNear(route, 47.3, 70, 3));
    }

    @Test
    public void bassGoesRoundNectarInTheWay() {
        List<double[]> nectar = new ArrayList<>();
        nectar.add(new double[] {110, 115});
        BassPlanner planner = FieldObstacles.planner(nectar);
        planner.findPath(new Node2D(110, 95), new Node2D(110, 128), Math.PI / 2);
        List<Node2D> route = planner.getResultList();
        assertTrue("found a route", route.size() >= 2);
        assertTrue("keeps clear of the nectar", !passesNear(route, 110, 115, 8));
    }

    @Test
    public void bassKeepsTheRobotsCornersOffAFlowerAsItTurns() {
        BassPlanner planner = FieldObstacles.planner(new ArrayList<>());
        planner.findPath(new Node2D(127.5, 115), new Node2D(127.5, 70), 0);

        assertTrue("found a way", !planner.getResultList().isEmpty());
        assertFalse(passesNear(planner.getResultList(), 137.7, 95, FieldObstacles.EFFECTIVE_RADIUS));
    }

    @Test
    public void clearanceIsTheGapToTheNearestThing() {
        assertEquals("the left wall", 20 - HALF_SIDE, FieldObstacles.clearance(20, 115, 0), 1e-9);
        assertEquals("its corner is nearer when turned", 20 - FieldObstacles.EFFECTIVE_RADIUS,
                FieldObstacles.clearance(20, 115, Math.PI / 4), 1e-9);
        assertEquals("the hive's leg", 60 - 48.6 - HALF_SIDE, FieldObstacles.clearance(60, 70, Math.PI), 1e-9);
        assertEquals("a flower", 141.5 - 3.8 - 120 - HALF_SIDE, FieldObstacles.clearance(46, 120, 0), 1e-9);
        assertTrue("overlapping the leg", FieldObstacles.clearance(50, 70, 0) < 0);
    }

    @Test
    public void aBallCanTouchThingsButNotLieInThem() {
        assertTrue("against the hive's leg", FieldObstacles.hasRoomForBall(48.6 + 1.4, 70, 1.4));
        assertFalse("partly in it", FieldObstacles.hasRoomForBall(48.6 + 1, 70, 1.4));
        assertFalse("in it", FieldObstacles.hasRoomForBall(47, 70, 1.4));
        assertTrue("against a wall", FieldObstacles.hasRoomForBall(FieldObstacles.FIELD_INCHES - 1.4, 30, 1.4));
        assertFalse("in a flower", FieldObstacles.hasRoomForBall(2, 47, 1.4));
    }

    @Test
    public void roomAroundIsWhatItsCornersLeaveAsItTurns() {
        double r = FieldObstacles.EFFECTIVE_RADIUS;
        assertEquals("beside a wall", 20 - r, FieldObstacles.roomAround(20, 115), 1e-9);
        assertEquals("beside the hive's leg", 60 - 48.6 - r, FieldObstacles.roomAround(60, 70), 1e-9);
        assertEquals("past the end of the leg", Math.hypot(55.2 - 48.6, 50 - 42.5) - r, FieldObstacles.roomAround(55.2, 42.5), 1e-9);
        assertTrue("where it fits at 45 degrees", FieldObstacles.clearance(55.2, 42.5, Math.PI / 4) > 0);
    }

    @Test
    public void aStraightDriveIsClearRoundTheLegButNotThroughIt() {
        assertFalse(FieldObstacles.isClear(pose(30, 70, 0), pose(65, 70, 0)));
        assertTrue(FieldObstacles.isClear(pose(30, 110, 0), pose(65, 110, 0)));
        assertFalse("into the wall", FieldObstacles.isClear(pose(72, 30, 270), pose(72, 8, 270)));
        assertFalse("its corner catches the leg as it turns", FieldObstacles.isClear(pose(58, 70, 180), pose(57.6, 45, 90)));
    }

    @Test
    public void outOfATightPlaceIsClearButFurtherInIsNot() {
        Pose besideTheLeg = pose(57, 70, 180); // a third of an inch from it
        assertTrue(FieldObstacles.isClear(besideTheLeg, pose(66, 70, 180)));
        assertFalse(FieldObstacles.isClear(besideTheLeg, pose(56, 70, 180)));
    }

    @Test
    public void roomToTurnIsTheNearestPlaceWithSpaceAllRound() {
        assertArrayEquals("room already", new double[] {72, 110}, FieldObstacles.roomToTurn(72, 110), 0);
        for (double[] tight : new double[][] {{57, 70}, {38, 60}, {135.5, 135.5}, {12.8, 51.9}, {94, 10}, {47, 100}}) {
            double[] roomy = FieldObstacles.roomToTurn(tight[0], tight[1]);
            assertTrue("room at " + roomy[0] + ", " + roomy[1], FieldObstacles.roomAround(roomy[0], roomy[1]) > FieldObstacles.CLEAR_INCHES);
            assertTrue("not far away", Math.hypot(roomy[0] - tight[0], roomy[1] - tight[1]) < 12);
        }
    }

    @Test
    public void bassCanStartFromThePlaceWithRoomToTurn() {
        double[] roomy = FieldObstacles.roomToTurn(57, 70); // beside the hive's leg
        BassPlanner planner = FieldObstacles.planner(new ArrayList<>());
        planner.findPath(new Node2D(roomy[0], roomy[1]), new Node2D(57.56, 30.09), 0);

        assertTrue(FieldObstacles.routeJoins(planner.getResultList(), roomy[0], roomy[1], 57.56, 30.09));
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return PoseFactory.degrees().of(x, y, headingDegrees);
    }
}
