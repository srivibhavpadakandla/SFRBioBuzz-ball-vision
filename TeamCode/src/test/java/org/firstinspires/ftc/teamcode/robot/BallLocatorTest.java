package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.helperClasses.BallLocator;
import org.junit.Test;

public class BallLocatorTest {
    private static final double RADIUS = 1.4;

    /** Where a ball at {forward, left} of the LENS shows up, worked out separately from BallLocator. */
    private static double[] view(double forward, double left, double height, double pitchUp) {
        double p = Math.toRadians(pitchUp);
        double up = RADIUS - height;
        double depth = forward * Math.cos(p) + up * Math.sin(p);
        return new double[] {-left / depth, (-forward * Math.sin(p) + up * Math.cos(p)) / depth};
    }

    @Test
    public void findsBallForSeveralTiltsAndMounts() {
        for (double pitch : new double[] {-35, -20, 0, 8}) {
            double[] seen = view(40, 12, 10, pitch);
            double[] ball = new BallLocator(10, pitch, 9, -3, 0).toRobot(seen[0], seen[1], RADIUS);
            assertArrayEquals("pitch " + pitch, new double[] {49, 9}, ball, 1e-9);
        }
    }

    @Test
    public void ballOnTheRightHasNegativeLeft() {
        assertTrue(new BallLocator(10, -20, 0, 0, 0).toRobot(0.2, 0, RADIUS)[1] < 0);
    }

    @Test
    public void addsRobotPose() {
        assertArrayEquals(new double[] {47, 70},
                BallLocator.toField(new double[] {10, 3}, 50, 60, 90), 1e-9);
    }

    @Test
    public void ignoresAnythingAtOrAboveTheHorizon() {
        BallLocator level = new BallLocator(10, 0, 0, 0, 0);
        assertNull(level.toRobot(0, 0, RADIUS));
        assertNull(level.toRobot(0, 0.2, RADIUS));
    }

    @Test
    public void unmeasuredOrUncalibratedCameraGivesNoPosition() {
        assertNull(new BallLocator(Double.NaN, Double.NaN, 0, 0, 0).toRobot(0, -0.3, RADIUS));
        assertNull(new BallLocator(10, -20, 0, 0, 0).toRobot(Double.NaN, Double.NaN, RADIUS));
    }

    @Test
    public void limelightOnTheTurretCanNeverSeeTheFloor() {
        double bottomEdge = -Math.tan(Math.toRadians(21)); // Limelight 3A sees 42 degrees vertically
        assertNull(new BallLocator(15.5, 62.6, 0, 0, 0).toRobot(0, bottomEdge, RADIUS)); // mount from the CAD
        assertNotNull(new BallLocator(15.5, -20, 0, 0, 0).toRobot(0, bottomEdge, RADIUS));
    }

    @Test
    public void goingToThePictureAndBackGivesTheSameSpot() {
        BallLocator locator = new BallLocator(7, -20, 10, 1, 0);
        double[] seen = locator.toView(new double[] {45, -8}, RADIUS);
        assertArrayEquals(new double[] {45, -8}, locator.toRobot(seen[0], seen[1], RADIUS), 1e-9);
        double[] field = BallLocator.toField(new double[] {45, -8}, 50, 60, 130);
        assertArrayEquals(new double[] {45, -8}, BallLocator.fromField(field[0], field[1], 50, 60, 130), 1e-9);
    }

    @Test
    public void ballBehindTheCameraIsNotInThePicture() {
        assertNull(new BallLocator(7, -20, 10, 0, 0).toView(new double[] {-30, 0}, RADIUS));
    }

    @Test
    public void allowsForACameraTurnedSideways() {
        // Turned 90 degrees left, so "ahead" in the picture is to the robot's left
        double[] seen = new BallLocator(10, -20, 0, 0, 0).toView(new double[] {40, 0}, RADIUS);
        assertArrayEquals(new double[] {5, 43},
                new BallLocator(10, -20, 5, 3, 90).toRobot(seen[0], seen[1], RADIUS), 1e-9);
    }

    @Test
    public void worksOutTiltAndTurnFromOneBall() {
        double[] seen = new BallLocator(7, -23, 10, 1, 4).toView(new double[] {30, 0}, RADIUS);
        assertArrayEquals(new double[] {-23, 4},
                BallLocator.solveAim(seen[0], seen[1], 7, 10, 1, 30, 0, RADIUS), 1e-9);
    }

    @Test
    public void refusesMeasurementsThatCannotBeRight() {
        assertNull("camera not measured", BallLocator.solveAim(0, 0, Double.NaN, 10, 0, 30, 0, RADIUS));
        assertNull("ball behind the camera", BallLocator.solveAim(0, 0, 7, 10, 0, 5, 0, RADIUS));
        assertNull("camera below the ball", BallLocator.solveAim(0, 0, 1, 10, 0, 30, 0, RADIUS));
    }

    @Test
    public void sizeGivesTheSameDistanceAsTheFloor() {
        BallLocator locator = new BallLocator(7, -20, 10, 0, 0);
        double[] seen = locator.toView(new double[] {50, 6}, RADIUS);
        double depth = locator.floorDepth(seen[0], seen[1], RADIUS);
        assertEquals(depth, BallLocator.sizeDepth(2 * RADIUS / depth, RADIUS), 1e-9);
        assertTrue("a ball held 6 in up looks much farther by the floor than by its size",
                new BallLocator(7 - 6, -20, 10, 0, 0).toView(new double[] {30, 0}, RADIUS)[1] > seen[1]);
    }
}
