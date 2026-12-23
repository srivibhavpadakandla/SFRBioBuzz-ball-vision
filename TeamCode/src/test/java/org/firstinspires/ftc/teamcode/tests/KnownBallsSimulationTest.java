package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.junit.Test;

/**
 * Version 1 on the simulated field: it goes from ball to ball by everything the camera has seen, and corrects its
 * aim on the way. The left hive's leg stands on x 46 to 48.6, y 50 to 91.4.
 */
public class KnownBallsSimulationTest extends V1OnTheField {
    private static final String DRIVING = "driving to the ball";

    @Test
    public void goesStraightToABallItSawBefore() throws InterruptedException {
        start(20, 30, 0);
        putBalls(new double[][] {{60, 30}, {64, 17}}); // when it has the first, the other is beside it, to the right
        assertTrue("it takes the first", sim.runUntil(() -> world.picked == 1, 10));
        double turnedBefore = sim.turnedDegrees;

        assertTrue("then the other", sim.runUntil(() -> world.picked == 2, 10));

        assertEquals("degrees it turned: not all the way round to find it", 60, sim.turnedDegrees - turnedBefore, 40);
    }

    @Test
    public void turnsToABallWhileItDrives() throws InterruptedException {
        start(20, 30, 0);
        putBalls(new double[][] {{80, 12}}); // about 20 degrees right of the camera
        letTheCameraLookFirst();
        double turnedBefore = sim.turnedDegrees;

        assertTrue("it sets off", sim.runUntil(() -> DRIVING.equals(sim.shown("doing")), 1));
        assertEquals("degrees it turned first", 0, sim.turnedDegrees - turnedBefore, 3);

        assertTrue("it takes it", sim.runUntil(() -> world.picked == 1, 10));
    }

    @Test
    public void correctsItsAimOnTheWay() throws InterruptedException {
        sensors.tooFar = -0.2; // so from the start the ball seems to be 10 in nearer than it is
        start(20, 30, 0);
        putBalls(new double[][] {{80, 30}});
        assertTrue("it gets going", sim.runUntil(() -> speed() > 15, 3));

        double[] slowest = {100};
        assertTrue("it takes the ball", sim.runUntil(() -> {
            slowest[0] = Math.min(slowest[0], speed());
            return world.picked == 1;
        }, 10));

        assertTrue("without stopping short of it first: " + slowest[0] + " in/s", slowest[0] > 5);
    }

    @Test
    public void goesOnThoughTheNextPicturesPutTheBallTooNearToTheLeg() throws InterruptedException {
        start(78, 77.6, 195);
        putBalls(new double[][] {{52, 70.6}});
        assertTrue("it sets off", sim.runUntil(() -> speed() > 5, 5));

        sensors.tooFar = 0.2; // as if it touched the leg: from this side, a corner would keep the intake from it

        assertTrue("it takes the ball", sim.runUntil(() -> world.picked == 1, 4));
    }

    @Test
    public void goesForAnotherBallWhenTheOneItDrivesToIsGone() throws InterruptedException {
        start(20, 36, 0);
        putBalls(new double[][] {{85, 36}, {88, 18}});
        assertTrue("it drives to the nearer one", sim.runUntil(() -> sim.pose().x() > 28, 5));

        world.balls.remove(0); // another robot was faster
        double[] nearest = {100};
        assertTrue("it takes the other one", sim.runUntil(() -> {
            Pose here = sim.pose();
            nearest[0] = Math.min(nearest[0], Math.hypot(here.x() - 85, here.y() - 36));
            return world.picked == 1;
        }, 10));

        assertTrue("without going to where the first was: " + nearest[0] + " in from it", nearest[0] > 12);
    }

    @Test
    public void remembersNectarThatIsInTheWayOfABall() throws InterruptedException {
        start(20, 30, 0);
        putBalls(new double[][] {{55, 30}, {20, 105}});
        putNectar(new double[][] {{36, 72}});
        sim.runUntil(() -> world.picked == 1, 10);
        assertEquals("it takes the first ball", 1, world.picked);

        assertTrue("and then the one behind the nectar", sim.runUntil(() -> world.picked == 2, 40));

        assertEquals("inches it pushed the nectar", 0, world.nectarPushedInches, 0.5);
    }

    @Test
    public void goesToShootThoughNectarLiesOnTheShootingSpot() throws InterruptedException {
        start(20, 71, 0); // beside the leg
        putBalls(new double[][] {{40, 71}});
        putNectar(new double[][] {{57, 30}, {57, 111}, {30, 100}, {30, 42}});

        assertTrue("it shoots", sim.runUntil(() -> world.shots == 1, 40));
    }

    @Test
    public void drivesThroughNectarRatherThanSqueezingPastItAlongTheWall() throws InterruptedException {
        start(128, 128, 180);
        putBalls(new double[][] {{108, 129}});
        putNectar(new double[][] {{95, 118}}); // the robot fits between this and the wall, but not while it turns

        assertTrue("it shoots", sim.runUntil(() -> world.shots == 1, 25));

        assertEquals("seconds spent pushing against the wall", 0, drivetrain.touchingSeconds(), 0.1);
    }

    @Test
    public void takesBallsTheModelOftenMisses() throws InterruptedException {
        sensors.missedShare = 0.3;
        sensors.distanceNoise = 0.07;
        start(20, 30, 0);
        putBalls(new double[][] {{60, 30}, {64, 17}, {80, 25}});

        assertTrue("it takes all three", sim.runUntil(() -> world.picked == 3, 25));
    }

    @Test
    public void makesRoomToTurnThoughItIsNotQuiteWhereItBelieves() throws InterruptedException {
        start(62, 70, 90); // it would just have room to turn there
        drivetrain.unknownObstacle = new double[] {48.6, 50, 51, 91.4}; // if the leg were not 2.4 in nearer than it believes
        putBalls(new double[0][]);

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 350, 15));

        assertEquals("seconds spent pushing against the leg", 0, drivetrain.touchingSeconds(), 0.25);
    }

    @Test
    public void movesAwayFromTheLegThatItsCornerCaught() throws InterruptedException {
        start(62.6, 70, 0); // facing away from the leg, so reversing would push against it
        drivetrain.unknownObstacle = new double[] {48.6, 50, 51.6, 91.4}; // the leg is 3 in nearer than it believes
        putBalls(new double[0][]);

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 350, 15));

        assertTrue("pushing for " + drivetrain.touchingSeconds() + " s", drivetrain.touchingSeconds() < 1.5);
    }

    @Test
    public void noticesItIsBlockedThoughTheBallSeemsToMove() throws InterruptedException {
        sensors.distanceNoise = 0.2; // so it corrects its aim again and again
        start(20, 30, 0);
        drivetrain.unknownObstacle = new double[] {50, 20, 53, 40};
        putBalls(new double[][] {{80, 30}});
        assertTrue("it drives into it", sim.runUntil(() -> drivetrain.touchingSeconds() > 0.1, 10));

        assertTrue("it backs away", sim.runUntil(() -> ElementVisionTest.BACKING_OFF.equals(sim.shown("doing")), 2));
    }

    private static double speed() {
        return Drivetrain.follower.velocity().linSpeed();
    }

    /** As in a match: it runs from init on. */
    private void letTheCameraLookFirst() throws InterruptedException {
        sim.gamepad.a = false;
        sim.run(1);
        sim.gamepad.a = true;
    }
}
