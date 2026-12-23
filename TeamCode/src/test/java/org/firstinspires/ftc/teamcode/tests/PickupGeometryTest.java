package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.FieldObstacles;
import org.junit.Test;

import java.util.Collections;
import java.util.List;

/** The left hive's leg stands on x 46 to 48.6, y 50 to 91.4. */
public class PickupGeometryTest {
    private static final List<double[]> NO_NECTAR = Collections.emptyList();
    private static final double CAMERA = PickupGeometry.CAMERA_FORWARD_INCHES;
    private static final double SHORTER_BY = PickupGeometry.INTAKE_FORWARD_INCHES - PickupGeometry.DRIVE_PAST_INCHES;

    @Test
    public void aBallStraightAheadPutsTheIntakeJustPastIt() {
        // Facing +y at (72, 72), a ball 20 in from the camera is 20 in plus the camera's offset from the centre
        double[] spot = pickupSpot(72, 72, 90, 0, 20);

        assertEquals(72, spot[0], 1e-9);
        assertEquals(72 + CAMERA + 20 - SHORTER_BY, spot[1], 1e-9);
        assertEquals(90, Math.toDegrees(spot[2]), 1e-9);
    }

    @Test
    public void aBallToTheRightTurnsTheRobotClockwise() {
        // Facing +x at (50, 50), a ball 10 in ahead of the camera and 45 degrees right is at (50 + CAMERA + 10, 40)
        double[] spot = pickupSpot(50, 50, 0, 45, 10);

        double toBall = Math.hypot(CAMERA + 10, 10);
        double travel = toBall - SHORTER_BY;
        assertEquals(50 + travel * (CAMERA + 10) / toBall, spot[0], 1e-9);
        assertEquals(50 + travel * -10 / toBall, spot[1], 1e-9);
        assertEquals(Math.toDegrees(Math.atan2(-10, CAMERA + 10)), Math.toDegrees(spot[2]), 1e-9);
        assertTrue(spot[2] < 0);
    }

    @Test
    public void theDistanceIsHowFarAheadNotHowFarAlongTheAngle() {
        // Facing +y, a ball 20 in ahead of the camera and 30 degrees left is 20 x tan(30) to the left
        double[] spot = pickupSpot(72, 72, 90, -30, 20);

        double left = 20 * Math.tan(Math.toRadians(30));
        double toBall = Math.hypot(CAMERA + 20, left);
        assertEquals(72 - (toBall - SHORTER_BY) * left / toBall, spot[0], 1e-9);
        assertEquals(72 + (toBall - SHORTER_BY) * (CAMERA + 20) / toBall, spot[1], 1e-9);
    }

    @Test
    public void aBallAlreadyAtTheIntakeNeverDrivesBackwards() {
        // A ball inside the robot's own outline would give a negative distance to drive
        double[] spot = pickupSpot(50, 50, 0, 0, -CAMERA);

        assertEquals(50, spot[0], 1e-9);
        assertEquals(50, spot[1], 1e-9);
    }

    @Test
    public void inTheOpenTheIntakeGoesRightOverTheBall() {
        Pose pose = PickupGeometry.pickupPose(pose(72, 30, 90), new double[] {72, 70});

        assertEquals(72, pose.x(), 1e-9);
        assertEquals(70 - SHORTER_BY, pose.y(), 1e-9);
    }

    @Test
    public void atAWallItStopsShortWithTheRollerStillOnTheBall() {
        Pose pose = PickupGeometry.pickupPose(pose(72, 40, 270), new double[] {72, 1.4});

        assertNotNull(pose);
        assertTrue("keeps off the wall", FieldObstacles.clearance(pose.x(), pose.y(), pose.heading()) >= FieldObstacles.CLEAR_INCHES);
    }

    @Test
    public void whereverItStopsAtAWallTheRollerSqueezesTheBall() {
        double[] ball = {72, 1.4};
        double touching = 1.25 + 1.4; // from the middle of a roller wheel to the middle of a ball, from the CAD
        double higher = 3.6 - 1.4; // the wheel's middle than the ball's
        for (int degrees = -30; degrees <= 30; degrees++) {
            double off = Math.toRadians(degrees);
            Pose pose = PickupGeometry.pickupPose(pose(72 + 30 * Math.sin(off), 1.4 + 30 * Math.cos(off), 270), ball);
            if (pose != null) {
                double ahead = Math.hypot(ball[0] - pose.x(), ball[1] - pose.y()) - PickupGeometry.INTAKE_FORWARD_INCHES;
                assertTrue(degrees + " degrees off square on", Math.hypot(ahead, higher) < touching - 0.1);
            }
        }
    }

    @Test
    public void aBallItsCornersWouldKeepItFromHasNoPickupPose() {
        assertNull("against the wall, at an angle", PickupGeometry.pickupPose(pose(30, 25, 315), new double[] {53, 1.4}));
        assertNull("beside the hive's leg, along it", PickupGeometry.pickupPose(pose(52, 36, 90), new double[] {51.5, 62}));
    }

    @Test
    public void thereIsAPlaceToTakeABallBesideTheLegFrom() {
        double[] ball = {51.5, 62};

        Pose place = PickupGeometry.placeToTakeItFrom(pose(52, 36, 90), ball, NO_NECTAR);

        assertNotNull(place);
        assertTrue("with room to turn", FieldObstacles.clearance(place.x(), place.y(), Math.PI / 4) > 0);
        assertNotNull("from where it can get to the ball", PickupGeometry.pickupPose(place, ball));
        assertTrue("on the ball's side of the leg", place.x() > 48.6);
    }

    @Test
    public void thereIsNoPlaceToTakeABallOutsideTheFieldFrom() {
        assertNull(PickupGeometry.placeToTakeItFrom(pose(72, 115, 90), new double[] {72, 150}, NO_NECTAR));
    }

    @Test
    public void isAtNeedsTheRightPlaceAndHeading() {
        Pose goal = pose(57.56, 30.09, 90);

        assertTrue(PickupGeometry.isAt(pose(59, 28, 85), goal));
        assertFalse("too far away", PickupGeometry.isAt(pose(62, 30.09, 90), goal));
        assertFalse("turned too far", PickupGeometry.isAt(pose(57.56, 30.09, 101), goal));
    }

    @Test
    public void goesRoundToWhereItDoesNotHaveToStopExactly() {
        assertCanStopTwoInchesOffAndTake("just beyond the end of the leg", new double[] {42, 41.6});
        assertCanStopTwoInchesOffAndTake("against the wall", new double[] {1.4, 90});
        assertCanStopTwoInchesOffAndTake("against the leg", new double[] {50, 70});
    }

    private static void assertCanStopTwoInchesOffAndTake(String where, double[] ball) {
        Pose place = PickupGeometry.placeToTakeItFrom(pose(72, 72, 100), ball, NO_NECTAR);
        assertNotNull(where, place);
        for (int degrees = 0; degrees < 360; degrees += 45) {
            double off = Math.toRadians(degrees);
            Pose here = pose(place.x() + 2 * Math.cos(off), place.y() + 2 * Math.sin(off), Math.toDegrees(place.heading()));
            assertTrue(where + ", 2 in off to " + degrees + " degrees", PickupGeometry.canTakeStraight(here, ball, NO_NECTAR));
        }
    }

    @Test
    public void knowsHowFarTheRobotHasToTurnToFaceABall() {
        Pose here = pose(72, 72, 90);

        assertEquals("ahead", 0, PickupGeometry.degreesToTheLeft(here, new double[] {72, 110}), 1e-9);
        assertEquals("left", 45, PickupGeometry.degreesToTheLeft(here, new double[] {52, 92}), 1e-9);
        assertEquals("right, and behind it", -135, PickupGeometry.degreesToTheLeft(here, new double[] {92, 52}), 1e-9);
    }

    @Test
    public void aSmallTurnLeftIsItsOwnSize() {
        assertEquals(10, headingChangeDegrees(80, 90), 1e-9);
        assertEquals(-10, headingChangeDegrees(90, 80), 1e-9);
    }

    @Test
    public void aTurnAcrossTheWrapAroundIsStillSmall() {
        // Headings jump between +180 and -180 degrees; turning from 175 to -175 is 10 degrees, not 350
        assertEquals(10, headingChangeDegrees(175, -175), 1e-9);
        assertEquals(-10, headingChangeDegrees(-175, 175), 1e-9);
        assertEquals(10, headingChangeDegrees(355, 5), 1e-9);
    }

    @Test
    public void doesNotDriveStraightAtABallWithNectarInTheWay() {
        Pose here = pose(72, 72, 0);
        double[] ball = {72, 112};

        assertFalse("it would push it along", canTake(here, ball, 74, 95));
        assertFalse("nearly in front of the intake", canTake(here, ball, 79, 95));
        assertFalse("right behind the ball: it drives a little past that", canTake(here, ball, 72, 118));
        assertTrue("its corner would only nudge it aside", canTake(here, ball, 81, 95));
        assertTrue("well past the ball", canTake(here, ball, 72, 125));
        assertTrue("behind the robot", canTake(here, ball, 72, 60));
    }

    private static boolean canTake(Pose here, double[] ball, double nectarX, double nectarY) {
        return PickupGeometry.canTakeStraight(here, ball, Collections.singletonList(new double[] {nectarX, nectarY}));
    }

    @Test
    public void knowsWhichBallsItCanDriveStraightAtOnceItFacesThem() {
        Pose besideTheLeg = pose(27.4, 74.7, 90);

        assertTrue("this side of the leg", PickupGeometry.canTakeStraight(besideTheLeg, new double[] {36, 90}, NO_NECTAR));
        assertTrue("behind it", PickupGeometry.canTakeStraight(besideTheLeg, new double[] {27.4, 40}, NO_NECTAR));
        assertFalse("behind the leg", PickupGeometry.canTakeStraight(besideTheLeg, new double[] {72, 70}, NO_NECTAR));
        assertFalse("against the wall: its corner would hit that first", PickupGeometry.canTakeStraight(besideTheLeg, new double[] {1.4, 90}, NO_NECTAR));
        assertTrue("square on it can", PickupGeometry.canTakeStraight(besideTheLeg, new double[] {1.4, 74.7}, NO_NECTAR));
    }

    private static double[] pickupSpot(double x, double y, double headingDegrees, double tx, double aheadOfCamera) {
        return PickupGeometry.pickupSpot(x, y, PickupGeometry.ballOnField(x, y, Math.toRadians(headingDegrees), tx, aheadOfCamera));
    }

    private static double headingChangeDegrees(double from, double to) {
        return PickupGeometry.headingChangeDegrees(Math.toRadians(from), Math.toRadians(to));
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return PoseFactory.degrees().of(x, y, headingDegrees);
    }
}
