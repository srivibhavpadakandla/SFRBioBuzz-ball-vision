package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import bass.BassPlanner;
import bass.geometry.Node2D;

public class FieldObstaclesTest {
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
}
