package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * Where to look from when there is nothing to see: places round the field. A ball right beside the robot is
 * out of the camera's view, but the next place sees it.
 */
final class Lookouts {
    private static final double[][] PLACES = {{28, 28}, {28, 71}, {28, 113}, {71, 113}, {113, 113}, {113, 71}, {113, 28}, {71, 28}};
    private static final double ELSEWHERE_INCHES = 40; // nearer than this it would see much the same

    private int next = 0;

    /** The next one that is somewhere else than here, facing the way the robot does now. */
    Pose next(Pose here) {
        Pose place;
        do {
            place = PoseFactory.degrees().of(PLACES[next][0], PLACES[next][1], Math.toDegrees(here.heading()));
            next = (next + 1) % PLACES.length;
        } while (here.distance(place) < ELSEWHERE_INCHES);
        return place;
    }
}
