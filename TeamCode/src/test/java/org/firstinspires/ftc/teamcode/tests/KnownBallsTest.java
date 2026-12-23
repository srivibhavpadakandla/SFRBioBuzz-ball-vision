package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** The robot stands at (72, 72) between the hives' legs, facing up the field, unless the test says so. */
public class KnownBallsTest {
    private static final double CAMERA = PickupGeometry.CAMERA_FORWARD_INCHES;
    private static final double CAMERA_Y = 72 + CAMERA;
    private static final double[] AHEAD = {72, 112};

    private final KnownBalls balls = new KnownBalls();
    private final BallsLeftAlone leftAlone = new BallsLeftAlone();
    private final Pose here = pose(72, 72, 90);

    @Test
    public void remembersABallThatIsOutOfViewNow() {
        see(here, AHEAD);

        for (int picture = 0; picture < 4; picture++) {
            see(pose(72, 72, 270));
        }

        assertTrue(knows(AHEAD));
        assertEquals(1, balls.pollen().size());
    }

    @Test
    public void putsABallWhereItWasSeenLast() {
        see(here, AHEAD);

        see(here, new double[] {74, 107}); // the first distance was a little off

        assertEquals(1, balls.pollen().size());
        assertArrayEquals(new double[] {74, 107}, balls.best(here, leftAlone, null), 1e-6);
    }

    @Test
    public void aBallSeenInTheWallLiesAgainstIt() {
        Pose facingTheWall = pose(72, 40, 270);

        see(facingTheWall, new double[] {72, -1}); // the distance is a little off

        assertArrayEquals(new double[] {72, 1.4}, balls.best(facingTheWall, leftAlone, null), 1e-6);
    }

    @Test
    public void aBallSeenInAHivesLegLiesInFrontOfIt() {
        Pose facingTheLeg = pose(80, 70, 180);

        see(facingTheLeg, new double[] {47, 70}); // the distance is a little off

        assertArrayEquals(new double[] {50, 70}, balls.best(facingTheLeg, leftAlone, null), 0.5);
    }

    @Test
    public void leavesABallOutsideTheFieldThere() {
        Pose facingTheWall = pose(72, 40, 270);

        see(facingTheWall, new double[] {72, -20}); // the walls are see-through

        assertNull(balls.best(facingTheWall, leftAlone, null));
    }

    @Test
    public void tellsBallsThatLieCloseTogetherApart() {
        double[] left = {70, 100};
        double[] right = {74, 100};
        see(here, left, right);

        see(here, right, left);

        assertEquals(2, balls.pollen().size());
    }

    @Test
    public void forgetsABallThatIsMissingFromThreePicturesInARow() {
        see(here, AHEAD);

        see(here);
        see(here);
        assertTrue("the model misses a ball now and then", knows(AHEAD));
        see(here, AHEAD);
        see(here);
        see(here);
        assertTrue("it was there again in between", knows(AHEAD));
        see(here);

        assertFalse(knows(AHEAD));
    }

    @Test
    public void keepsABallTheCameraMayNotShow() {
        assertKept("at the edge of the picture", new double[] {72 - 30 * Math.tan(Math.toRadians(21)), CAMERA_Y + 30});
        assertKept("nearly under the camera", new double[] {72, CAMERA_Y + 8});
        assertKept("far away", new double[] {72, CAMERA_Y + 52});
    }

    private void assertKept(String where, double[] ball) {
        see(here, ball);
        for (int picture = 0; picture < 4; picture++) {
            see(here);
        }
        assertTrue(where, knows(ball));
    }

    @Test
    public void forgetsABallTheRobotHasTaken() {
        see(here, AHEAD, new double[] {60, 110});

        balls.removeTaken(pose(72, 108, 90));

        assertFalse(knows(AHEAD));
        assertEquals("the other one is still there", 1, balls.pollen().size());
    }

    @Test
    public void choosesTheBallItCanHaveSoonest() {
        double[] behind = {72, 42};
        see(here, AHEAD);
        see(pose(72, 72, 270), behind);

        assertArrayEquals("though the one behind it is nearer", AHEAD, balls.best(here, leftAlone, null), 1e-6);
        assertArrayEquals(behind, balls.best(pose(72, 72, 270), leftAlone, null), 1e-6);
    }

    @Test
    public void skipsABallItCannotDriveStraightTo() {
        Pose besideTheLeg = pose(27.4, 74.7, 0);
        double[] behindTheLeg = {72, 70};
        see(besideTheLeg, behindTheLeg);
        assertNull(balls.best(besideTheLeg, leftAlone, null));

        double[] inTheOpen = {20, 120};
        see(pose(27.4, 74.7, 90), inTheOpen);

        assertArrayEquals(inTheOpen, balls.best(besideTheLeg, leftAlone, null), 1e-6);
        assertTrue("but it still knows of the other", knows(behindTheLeg));
    }

    @Test
    public void skipsABallWithNectarInTheWayAlsoWhenThatIsOutOfView() {
        double[] behind = {72, 42};
        seeNectar(here, new double[] {74, 95});
        see(here, AHEAD);
        see(pose(72, 72, 270), behind);

        assertArrayEquals("though the other one is sooner", behind, balls.best(here, leftAlone, null), 1e-6);
        assertArrayEquals("from the other side it can", AHEAD, balls.best(pose(72, 135, 270), leftAlone, null), 1e-6);
    }

    @Test
    public void goesOnToABallAgainstTheWallThoughItDriftsALittle() {
        double[] againstTheWall = {72, 1.4};
        Pose tooFarAside = pose(75.8, 31, 263); // from there its corner would keep it a little short
        see(tooFarAside, againstTheWall);
        assertNull("it wouldn't start from there", balls.best(tooFarAside, leftAlone, againstTheWall));

        assertArrayEquals("but it is on its way", againstTheWall, balls.bestOnTheWay(tooFarAside, leftAlone, againstTheWall), 1e-6);
        seeNectar(tooFarAside, new double[] {74, 20});
        assertNull("not with nectar in the way", balls.bestOnTheWay(tooFarAside, leftAlone, againstTheWall));
    }

    @Test
    public void forgetsNectarThatIsGone() {
        seeNectar(here, new double[] {74, 95});
        see(here, AHEAD);
        assertNull("one picture without it is not enough", balls.best(here, leftAlone, null));

        see(here, AHEAD);
        see(here, AHEAD);

        assertArrayEquals(AHEAD, balls.best(here, leftAlone, null), 1e-6);
        assertEquals(0, balls.nectar().size());
    }

    @Test
    public void skipsABallItLeavesAlone() {
        double[] nearer = {72, 102};
        see(here, nearer, new double[] {80, 125});

        leftAlone.giveUpOn(nearer);

        assertArrayEquals(new double[] {80, 125}, balls.best(here, leftAlone, null), 1e-6);
    }

    @Test
    public void sticksToABallUnlessAnotherIsClearlyBetter() {
        double[] nearer = {72, 106};
        double[] slightlyFarther = {72, 113};
        double[] muchFarther = {72, 130};
        see(here, nearer, slightlyFarther, muchFarther);

        assertArrayEquals(nearer, balls.best(here, leftAlone, null), 1e-6);
        assertArrayEquals(slightlyFarther, balls.best(here, leftAlone, slightlyFarther), 1e-6);
        assertArrayEquals(nearer, balls.best(here, leftAlone, muchFarther), 1e-6);
    }

    private boolean knows(double[] ball) {
        return balls.pollen().stream().anyMatch(known -> Math.hypot(known[0] - ball[0], known[1] - ball[1]) < 1);
    }

    /** A picture from there with these pollen balls on the field in it, and no others. */
    private void see(Pose from, double[]... pollen) {
        balls.see(picture(from, pollen), picture(from), from);
    }

    private void seeNectar(Pose from, double[]... nectar) {
        balls.see(picture(from), picture(from, nectar), from);
    }

    private static List<double[]> picture(Pose from, double[]... onField) {
        List<double[]> seen = new ArrayList<>();
        for (double[] ball : onField) {
            double dx = ball[0] - from.x();
            double dy = ball[1] - from.y();
            double ahead = dx * Math.cos(from.heading()) + dy * Math.sin(from.heading()) - CAMERA;
            double left = -dx * Math.sin(from.heading()) + dy * Math.cos(from.heading());
            seen.add(new double[] {-Math.toDegrees(Math.atan2(left, ahead)), ahead});
        }
        return seen;
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return PoseFactory.degrees().of(x, y, headingDegrees);
    }
}
