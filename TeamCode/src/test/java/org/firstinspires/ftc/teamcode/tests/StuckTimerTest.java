package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.junit.Test;

public class StuckTimerTest {
    private static final double LOOP_SECONDS = 0.02;
    private final StuckTimer timer = new StuckTimer();

    @Test
    public void aRobotThatStandsStillIsStuckAfterASecond() {
        timer.restart(at(20, 30, 90), 5);

        assertFalse(timer.isStuck(at(20, 30, 90), 2, 5.9));
        assertTrue(timer.isStuck(at(20, 30, 90), 2, 6.1));
    }

    @Test
    public void aRobotThatShakesButGoesNowhereIsStuckToo() {
        assertTrue(isEverStuck(0.5, i -> at(20 + 0.06 * Math.sin(i), 30 + 0.06 * Math.cos(2 * i), 90 + 0.2 * Math.sin(3 * i))));
    }

    @Test
    public void aRobotThatKeepsMovingIsNot() {
        assertFalse(isEverStuck(2, i -> at(20 + 2.5 * LOOP_SECONDS * i, 30, 90))); // 2.5 inches a second
    }

    @Test
    public void turningOnTheSpotIsMoving() {
        assertFalse(isEverStuck(0.5, i -> at(20, 30, 175 + 5 * LOOP_SECONDS * i))); // 5 degrees a second, past 180
    }

    @Test
    public void slowerThanThatIsStuck() {
        assertTrue(isEverStuck(2, i -> at(20 + 1.5 * LOOP_SECONDS * i, 30, 90)));
    }

    @Test
    public void startsAgainAfterStandingStillOnPurpose() {
        timer.restart(at(20, 30, 90), 0);
        timer.restart(at(20, 30, 90), 10);

        assertFalse(timer.isStuck(at(20, 30, 90), 2, 10.5));
    }

    private interface Moving {
        Pose at(int loop);
    }

    private boolean isEverStuck(double inches, Moving robot) {
        for (int i = 0; i * LOOP_SECONDS < 5; i++) {
            if (timer.isStuck(robot.at(i), inches, i * LOOP_SECONDS)) {
                return true;
            }
        }
        return false;
    }

    private static Pose at(double x, double y, double degrees) {
        return PoseFactory.degrees().of(x, y, degrees);
    }
}
