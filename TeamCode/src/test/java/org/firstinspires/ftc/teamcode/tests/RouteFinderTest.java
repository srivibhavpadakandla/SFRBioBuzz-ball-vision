package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.Test;

/** The left hive's leg stands on x 46 to 48.6, y 50 to 91.4. */
public class RouteFinderTest {
    private static final double SHORTER_BY = PickupGeometry.INTAKE_FORWARD_INCHES - PickupGeometry.DRIVE_PAST_INCHES;
    private final RouteFinder routes = new RouteFinder();

    @Test
    public void turnsToTheBallOnTheWayAndDrivesTheLastBitStraightAtIt() {
        Path way = routes.overBall(pose(20, 30, 40), new double[] {80 + SHORTER_BY, 30});

        assertEquals("ends with the ball in the intake", 80, way.endPose().x(), 1e-6);
        assertEquals("sets off as it stands", 40, headingAt(way, 20), 0.5);
        assertEquals("turning", 20, headingAt(way, 42.5), 0.5);
        assertEquals("15 in before the end", 0, headingAt(way, 65), 0.5);
        assertEquals("at the end", 0, headingAt(way, 80), 0.5);
    }

    @Test
    public void turnsRightAwayWhenTheBallIsNear() {
        Path way = routes.overBall(pose(20, 30, 7), new double[] {30 + SHORTER_BY, 30});

        assertEquals("a third of the way", 0, headingAt(way, 23.4), 0.5);
    }

    @Test
    public void turnsOnTheSpotFirstForABallThatIsTooFarAside() {
        assertNotNull("time enough to turn on the way", routes.overBall(pose(20, 30, 60), new double[] {60, 30}));
        assertNull(routes.overBall(pose(20, 30, 60), new double[] {45, 30}));
        assertNull(routes.overBall(pose(20, 30, -60), new double[] {45, 30}));
    }

    @Test
    public void turnsOnTheSpotFirstIfItsCornerWouldHitTheLegOnTheWay() {
        double[] alongTheLeg = {57.9, 78};

        assertNotNull("facing the ball it fits", routes.overBall(pose(57.9, 30, 90), alongTheLeg));
        assertNull(routes.overBall(pose(57.9, 30, 45), alongTheLeg));
    }

    @Test
    public void setsOffOnceItAsGoodAsFacesTheBall() {
        double[] closeAlongTheLeg = {57.69, 80}; // it only just fits

        assertNull(routes.overBall(pose(57.69, 35, 87), closeAlongTheLeg));
        assertNotNull("or it could turn from side to side for ever", routes.overBall(pose(57.69, 35, 88.5), closeAlongTheLeg));
    }

    @Test
    public void knowsWhetherTheRobotFitsAllAlongAWay() {
        Pose here = pose(110, 131, 180);
        Pose square = pose(80, 131, 180);
        Pose turned = pose(80, 131, 270);

        assertTrue("square to the wall", RouteFinder.fits(here, Paths.line(here, square).linear(here, square)));
        assertFalse("its corner would touch the wall halfway through the turn",
                RouteFinder.fits(here, Paths.line(here, turned).linear(here, turned)));
    }

    /** On a way along the x axis of the field. */
    private static double headingAt(Path way, double x) {
        double from = way.curve.get(0).x();
        double to = way.curve.get(1).x();
        return PickupGeometry.headingChangeDegrees(0, way.heading((x - from) / (to - from)));
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return PoseFactory.degrees().of(x, y, headingDegrees);
    }
}
