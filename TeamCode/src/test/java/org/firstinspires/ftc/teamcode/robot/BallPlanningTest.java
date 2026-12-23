package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.helperClasses.AutoBudget;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallAssist;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallRoute;
import org.firstinspires.ftc.teamcode.robot.helperClasses.PoseHistory;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class BallPlanningTest {
    private static final double[] HOME = {0, 0};
    private final BallRoute route = new BallRoute(30, 0.5, 4);

    private static BallMap.Ball ball(int id, double x, double y) {
        return new BallMap.Ball(id, x, y);
    }

    private static String ids(List<BallMap.Ball> balls) {
        StringBuilder text = new StringBuilder();
        for (BallMap.Ball ball : balls) {
            text.append(ball.id);
        }
        return text.toString();
    }

    @Test
    public void groupBeatsACloserSingleBall() {
        List<BallMap.Ball> balls = Arrays.asList(
                ball(1, -20, 0), ball(2, 30, 0), ball(3, 34, 0), ball(4, 38, 0));
        assertEquals("234", ids(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 1, 4, 20)));
    }

    @Test
    public void neverPlansMoreThanFits() {
        List<BallMap.Ball> balls = new ArrayList<>();
        for (int i = 1; i <= 9; i++) {
            balls.add(ball(i, 10 + 3 * i, 0));
        }
        assertEquals(4, route.best(balls, HOME, BallRoute.straight(HOME, HOME), 0, 4, 20).size());
        assertEquals(1, route.best(balls, HOME, BallRoute.straight(HOME, HOME), 3, 4, 20).size());
        assertTrue(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 4, 4, 20).isEmpty());
        assertTrue(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 6, 4, 20).isEmpty());
    }

    @Test
    public void leavesBallsItCannotBringBackInTime() {
        List<BallMap.Ball> balls = Arrays.asList(ball(1, 15, 0), ball(2, 90, 0));
        assertEquals("1", ids(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 0, 4, 3)));
        assertTrue(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 0, 4, 1).isEmpty());
        assertTrue(route.best(balls, HOME, BallRoute.straight(HOME, HOME), 0, 4, -5).isEmpty());
    }

    @Test
    public void usesRealDrivingDistancesAndLeavesBallsItCannotReach() {
        List<BallMap.Ball> balls = Arrays.asList(ball(1, 20, 0), ball(2, 0, 30), ball(3, 10, 0));
        BallRoute.Legs aroundAWall = new BallRoute.Legs() {
            @Override
            public double fromStart(BallMap.Ball ball) {
                return ball.id == 1 ? 200 : ball.id == 3 ? Double.POSITIVE_INFINITY : Math.hypot(ball.x, ball.y);
            }

            @Override
            public double toHome(BallMap.Ball ball) {
                return fromStart(ball);
            }
        };
        assertEquals("the far ball in the open beats the near one behind a wall",
                "2", ids(route.best(balls, HOME, aroundAWall, 3, 4, 20)));
        assertEquals("with room for more, the unreachable ball is still left out",
                "2", ids(route.best(balls, HOME, aroundAWall, 0, 4, 60)));
    }

    @Test
    public void intakeStopsShortOfTheBallFacingIt() {
        assertArrayEquals(new double[] {22.4, 0, 0}, BallAssist.intakeSpot(ball(1, 30, 0), 0, 0, 7.6), 1e-9);
        assertArrayEquals(new double[] {0, -22.4, -90}, BallAssist.intakeSpot(ball(1, 0, -30), 0, 0, 7.6), 1e-9);
    }

    @Test
    public void comesAtABallFromAnotherSideWhenStraightInIsBlocked() {
        // Nothing west of x = 25 is allowed, so the two diagonal approaches fail and it comes from the south
        double[] spot = BallAssist.otherIntakeSpot(ball(1, 30, 0), 0, 0, 7.6, side -> side[0] > 25);
        assertArrayEquals(new double[] {30, -7.6, 90}, spot, 1e-9);
        assertNull(BallAssist.otherIntakeSpot(ball(1, 30, 0), 0, 0, 7.6, side -> false));
    }

    @Test
    public void budgetLeavesTimeToShootAndPark() {
        AutoBudget budget = new AutoBudget(30, 4, 2, 30);
        assertEquals(11, budget.untilShooting(10, 90), 1e-9); // 30 - 10 - 4 - 2 - 3
        assertFalse(budget.mustGoBack(10, 60, 90));
        assertTrue(budget.mustGoBack(19, 60, 90));
        assertTrue(budget.mustGoBack(29, 0, 90));
    }

    @Test
    public void matchesAPictureWithThePoseItWasTakenAt() {
        PoseHistory history = new PoseHistory(1);
        history.add(0, 0, 0, 170);
        history.add(100_000_000, 10, 20, -170); // 190, so it turned 20 degrees left
        assertArrayEquals(new double[] {5, 10, 180}, history.at(50_000_000), 1e-9);
        assertNull("newer than any pose", history.at(200_000_000));
        history.add(1_050_000_000, 10, 20, -170);
        assertNull("older than what's kept", history.at(50_000_000));
    }

    @Test
    public void assistTurnsTowardTheBall() {
        double left = BallAssist.bearing(ball(1, 10, 10), 0, 0, 0);
        assertEquals(45, left, 1e-9);
        assertTrue("drive() turns left with negative power", BallAssist.turnPower(left, 0.01, 0.5) < 0);
        assertEquals(0.5, BallAssist.turnPower(-170, 0.01, 0.5), 1e-9);
        assertEquals(-20, BallAssist.bearing(ball(1, -10, 0), 0, 0, 200), 1e-9);
    }

    @Test
    public void assistKeepsItsBallAndIgnoresOnesBehind() {
        List<BallMap.Ball> balls = Arrays.asList(ball(1, 40, 0), ball(2, 20, 5), ball(3, -5, 0));
        assertEquals(2, BallAssist.choose(balls, 0, 0, 0, -1, 60).id);
        assertEquals(1, BallAssist.choose(balls, 0, 0, 0, 1, 60).id);
        assertNull(BallAssist.choose(balls, 0, 0, 90, 1, 60));
    }
}
