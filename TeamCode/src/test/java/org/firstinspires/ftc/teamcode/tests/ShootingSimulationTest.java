package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

/** Version 1 on the simulated field: what can go wrong while it stands at the shooting spot. */
public class ShootingSimulationTest extends V1OnTheField {
    private static final double[][] FOUR_ON_THE_AUDIENCE_SIDE = {{100, 30}, {106, 30}, {112, 30}, {118, 30}};

    @Test
    public void aWrongBallCountDoesNotKeepItThere() throws InterruptedException {
        sensors.flywheelSurge = 40; // in and out of the speeds it may shoot at, so it feeds on and off
        startWithFourInside();
        world.balls.clear(); // it counted four, and there are none

        assertTrue("it tries to shoot", sim.runUntil(() -> "firing".equals(sim.shown("shooting")), 20));
        assertTrue("then it knows it is empty", sim.runUntil(() -> "0".equals(sim.shown("balls inside")), 8));
    }

    @Test
    public void holdsItsFireWhileTheDriverMovesAStickAndThenGoesOn() throws InterruptedException {
        startWithFourInside();
        assertTrue("it shoots", sim.runUntil(() -> world.shots == 1, 20));

        sim.gamepad.left_stick_x = 0.1f; // too little to drive away on
        sim.run(0.1);
        int shots = world.shots;
        sim.run(BallCollectAndShootTest.GIVE_UP_WAITING_SECONDS + 1);
        assertEquals("shots after that", shots, world.shots);

        sim.gamepad.left_stick_x = 0;
        assertTrue("it shoots the rest", sim.runUntil(() -> world.shots == 4, 10));
    }

    @Test
    public void letsAtMostOneMoreBallGoOnceTheHiveTips() throws InterruptedException {
        startWithFourInside();
        assertTrue("it shoots", sim.runUntil(() -> world.shots == 1, 20));

        for (int i = 0; i < V1SimWorld.BALLS_TO_TIP; i++) { // as when our partner fills it
            V1SimWorld.Ball ball = new V1SimWorld.Ball();
            ball.where = V1SimWorld.Where.HIVE;
            world.balls.add(ball);
        }
        sim.run(2);

        assertEquals("the hive tipped", 1, world.tips);
        assertTrue("balls shot: " + world.shots, world.shots <= 2);
    }

    @Test
    public void shootsWhatItHasBeforeItGoesRoundTheHiveForMore() throws InterruptedException {
        start(71, 45, 90); // between the hives
        putBalls(new double[][] {{71, 75}, {30, 71}}); // the second is behind the left hive's leg

        assertTrue("it does something", sim.runUntil(() -> world.shots == 1 || world.picked == 2, 40));

        assertEquals("shots before it took the second", 1, world.shots);
        assertTrue("then it goes round for the second", sim.runUntil(() -> world.picked == 2, 40));
    }

    @Test
    public void goesOnCollectingWhenAFewBallsAreGoneJustBeforeItGetsThere() throws InterruptedException {
        start(20, 30, 0);
        putBalls(new double[][] {{50, 30}, {75, 30}, {100, 30}, {110, 55}});
        V1SimWorld.Ball last = world.balls.get(3);
        boolean[] believedToBeFull = {false};

        sim.runUntil(() -> {
            Pose here = sim.pose();
            world.balls.removeIf(ball -> ball != last && Math.hypot(ball.x - here.x(), ball.y - here.y()) < 16); // under its camera
            believedToBeFull[0] |= "4".equals(sim.shown("balls inside"));
            return world.picked == 1;
        }, 25);

        assertFalse("it took itself to be full", believedToBeFull[0]);
        assertEquals("it takes the last one", 1, world.picked);
    }

    @Test
    public void goesToShootWhenItCanTakeNoMoreThoughItCountedNone() throws InterruptedException {
        start(75, 30, 0);
        putBalls(new double[][] {{100, 30}, {100, 50}, {80, 60}, {60, 40}, {90, 100}, {110, 80}});
        for (int i = 0; i < V1SimWorld.ROBOT_HOLDS; i++) { // they went past a beam break that doesn't work
            V1SimWorld.Ball ball = new V1SimWorld.Ball();
            ball.where = V1SimWorld.Where.ROBOT;
            world.balls.add(ball);
        }

        assertTrue("it shoots them", sim.runUntil(() -> world.shots == V1SimWorld.ROBOT_HOLDS, 60));
    }

    private void startWithFourInside() throws InterruptedException {
        start(75, 30, 0);
        putBalls(FOUR_ON_THE_AUDIENCE_SIDE);
        world.setFarSideUp(false);
        assertTrue("it picks up four", sim.runUntil(() -> "4".equals(sim.shown("balls inside")), 25));
    }
}
