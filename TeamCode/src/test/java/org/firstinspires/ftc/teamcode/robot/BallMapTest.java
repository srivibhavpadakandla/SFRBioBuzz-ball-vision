package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.junit.Test;

import java.util.Arrays;

public class BallMapTest {
    private static final BallMap.View LOOKING_AWAY = (x, y) -> false;
    private static final BallMap.View LOOKING_AT_IT = (x, y) -> true;
    private final BallMap map = new BallMap(5, 3, 4, 10);

    private void see(double time, double[]... balls) {
        map.update(Arrays.asList(balls), time, LOOKING_AT_IT);
    }

    private BallMap.Ball confirmOneAt(double x, double y) {
        for (int i = 0; i < 3; i++) {
            see(i * 0.1, new double[] {x, y});
        }
        return map.balls().get(0);
    }

    @Test
    public void needsSeveralPictures() {
        see(0, new double[] {30, 30});
        see(0.1, new double[] {30, 30});
        assertTrue(map.balls().isEmpty());
        see(0.2, new double[] {30, 30});
        assertEquals(1, map.balls().size());
    }

    @Test
    public void averagesJitter() {
        see(0, new double[] {29, 30});
        see(0.1, new double[] {31, 30});
        see(0.2, new double[] {30, 30});
        assertEquals(30, map.balls().get(0).x, 1e-9);
    }

    @Test
    public void followsARollingBallUnderTheSameId() {
        int id = confirmOneAt(30, 30).id;
        for (int i = 1; i <= 6; i++) {
            see(0.2 + i * 0.1, new double[] {30 + 2 * i, 30});
        }
        assertNotNull(map.get(id));
        assertTrue(map.get(id).x > 37);
        assertEquals(1, map.balls().size());
    }

    @Test
    public void remembersABallAfterLookingAway() {
        BallMap.Ball ball = confirmOneAt(30, 30);
        for (int i = 0; i < 20; i++) {
            map.update(Arrays.<double[]>asList(), 1 + i * 0.1, LOOKING_AWAY);
        }
        assertNotNull(map.get(ball.id));
        map.update(Arrays.<double[]>asList(), 11, LOOKING_AWAY);
        assertNull("too old", map.get(ball.id));
    }

    @Test
    public void dropsABallThatIsGoneWhenLookedAt() {
        BallMap.Ball ball = confirmOneAt(30, 30);
        for (int i = 0; i < 3; i++) {
            see(0.3 + i * 0.1);
        }
        assertNotNull("one bad picture must not lose it", map.get(ball.id));
        see(0.6);
        assertNull(map.get(ball.id));
    }

    @Test
    public void forgetsOnlyTheBallAtTheIntake() {
        for (int i = 0; i < 3; i++) {
            see(i * 0.1, new double[] {30, 30}, new double[] {50, 50});
        }
        map.collected(31, 30, 8);
        assertEquals(1, map.balls().size());
        assertEquals(50, map.balls().get(0).x, 1e-9);
        map.collected(0, 0, 8);
        assertEquals("nothing near the intake", 1, map.balls().size());
    }

    @Test
    public void skippedBallIsNotOfferedAgain() {
        map.skip(confirmOneAt(30, 30));
        see(0.4, new double[] {30, 30});
        assertTrue(map.balls().isEmpty());
    }

    @Test
    public void onlyAcceptsBallsOnOurSide() {
        assertTrue(BallVisionConfig.isOurs(40, 60, RobotConfig.AllianceColor.RED));
        assertFalse(BallVisionConfig.isOurs(65, 60, RobotConfig.AllianceColor.RED));
        assertFalse(BallVisionConfig.isOurs(100, 60, RobotConfig.AllianceColor.RED));
        assertTrue(BallVisionConfig.isOurs(100, 60, RobotConfig.AllianceColor.BLUE));
        assertFalse(BallVisionConfig.isOurs(100, 145, RobotConfig.AllianceColor.BLUE));
    }
}
