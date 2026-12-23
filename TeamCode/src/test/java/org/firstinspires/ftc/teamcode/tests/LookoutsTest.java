package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.FieldObstacles;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class LookoutsTest {
    private static final double BESIDE_THE_ROBOT_INCHES = 18; // nearer than this the camera can miss a ball
    private static final double WELL_IN_VIEW_INCHES = 60;
    private final Lookouts lookouts = new Lookouts();

    @Test
    public void eachIsSomewhereElseWithRoomToTurn() {
        Pose here = PoseFactory.degrees().of(28, 28, 90);
        for (int i = 0; i < 20; i++) {
            Pose next = lookouts.next(here);
            assertTrue("from " + here + " to " + next, next.distance(here) >= 40);
            assertTrue("room at " + next, FieldObstacles.roomAround(next.x(), next.y()) > FieldObstacles.CLEAR_INCHES);
            here = next;
        }
    }

    @Test
    public void everySpotOnTheFloorIsInViewFromOneOfThem() {
        List<Pose> places = new ArrayList<>();
        Pose here = PoseFactory.degrees().of(70, 70, 0);
        for (int i = 0; i < 8; i++) {
            here = lookouts.next(here);
            places.add(here);
        }
        for (double x = 2; x < FieldObstacles.FIELD_INCHES; x += 5) {
            for (double y = 2; y < FieldObstacles.FIELD_INCHES; y += 5) {
                assertTrue("a ball at " + x + ", " + y, isInViewFromOneOf(places, x, y));
            }
        }
    }

    private static boolean isInViewFromOneOf(List<Pose> places, double x, double y) {
        for (Pose place : places) {
            double distance = Math.hypot(x - place.x(), y - place.y());
            if (distance > BESIDE_THE_ROBOT_INCHES && distance < WELL_IN_VIEW_INCHES) {
                return true;
            }
        }
        return false;
    }
}
