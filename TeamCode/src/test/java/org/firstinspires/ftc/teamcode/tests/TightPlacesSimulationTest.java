package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

/**
 * Version 1 on the simulated field, in the places where it used to get stuck for good: pollen close to a
 * hive leg or a wall, too little room to turn, very short drives, and things in the way that are not on its
 * map. The left hive's leg stands on x 46 to 48.6, y 50 to 91.4.
 */
public class TightPlacesSimulationTest extends V1OnTheField {
    private double[] spot; // {x, y, heading} to drive to, for startOnTheWayToTheSpot

    @Test
    public void leavesABallBehindTheLegAndTakesAnother() throws InterruptedException {
        start(52, 36, 90);
        putBalls(new double[][] {{51.5, 62}, {16, 36}}); // straight ahead but beside the leg, and in the open

        assertTrue("it takes the one in the open", sim.runUntil(() -> world.picked == 1, 20));

        assertEquals("the one by the leg is still there", V1SimWorld.Where.FLOOR, world.balls.get(0).where);
        assertNeverPushed();
    }

    @Test
    public void takesABallOnTheOtherSideOfTheLegHeadOn() throws InterruptedException {
        start(27.4, 74.7, 330);
        putBalls(new double[][] {{72, 70}}); // the leg is in between

        assertHasTheBallItDrivesAt(); // instead of pushing it away with its side

        assertNeverPushed();
    }

    @Test
    public void hasABallAgainstTheWallOnceItHasDrivenAtIt() throws InterruptedException {
        start(76.7, 31, 261); // 9 degrees off square on: driving straight at it, its corner would keep it a little short
        putBalls(new double[][] {{72, 1.4}});

        assertHasTheBallItDrivesAt();

        assertNeverPushed();
    }

    @Test
    public void takesACloseBallItTurnedPastWithASlowCamera() throws InterruptedException {
        sensors.ballModelSeconds = 0.5;
        start(86, 110, 90);
        putBalls(new double[][] {{72, 100}});

        assertTrue("it takes it", sim.runUntil(() -> world.picked == 1, 15));
    }

    @Test
    public void doesNotKeepSwingingBetweenTwoBallsWithASlowCamera() throws InterruptedException {
        sensors.ballModelSeconds = 0.5; // each picture is from when it still faced the other one
        start(88.4, 110, 180);
        putBalls(new double[][] {{72, 100}, {72, 72}});

        assertTrue("it takes one", sim.runUntil(() -> world.picked == 1, 15));
    }

    @Test
    public void aimsWellAtABallItFirstSawWhileItTurned() throws InterruptedException {
        sensors.ballModelSeconds = 0.5;
        sensors.webcamSeconds = 0.15;
        start(28, 120, 90);
        putBalls(new double[][] {{95, 120}});

        assertHasTheBallItDrivesAt();

        assertEquals("inches beside the middle of the intake", 0, sim.pose().y() - 120, 2);
    }

    @Test
    public void takesABallBesideTheLegSquareOnAndGoesOn() throws InterruptedException {
        start(80, 70, 180);
        putBalls(new double[][] {{51.5, 70}, {80, 105}});

        assertTrue("it takes the one beside the leg", sim.runUntil(() -> world.picked == 1, 10));
        assertTrue("then the other one", sim.runUntil(() -> world.picked == 2, 20));

        assertNeverPushed();
    }

    @Test
    public void takesABallAgainstTheWallSquareOnAndGoesOn() throws InterruptedException {
        start(72, 40, 270);
        putBalls(new double[][] {{72, 1.4}, {40, 25}});

        assertTrue("it takes the one against the wall", sim.runUntil(() -> world.picked == 1, 10));
        assertTrue("then the other one", sim.runUntil(() -> world.picked == 2, 20));

        assertNeverPushed();
    }

    @Test
    public void leavesABallAgainstTheWallThatItsCornerWouldKeepItFrom() throws InterruptedException {
        start(30, 25, 315);
        putBalls(new double[][] {{53, 1.4}, {30, 70}});

        assertTrue("it takes the one in the open", sim.runUntil(() -> world.picked == 1, 20));

        assertEquals("the one against the wall is still there", V1SimWorld.Where.FLOOR, world.balls.get(0).where);
        assertNeverPushed();
    }

    @Test
    public void drivesOutFromBesideTheLegToShoot() throws InterruptedException {
        spot = new double[] {57.56, 30.09, 90};
        startOnTheWayToTheSpot(58, 70, 180);

        assertTrue("it gets there", sim.runUntil(() -> Math.hypot(sim.pose().x() - 57.56, sim.pose().y() - 30.09) < 4, 10));

        assertNeverPushed();
    }

    @Test
    public void finishesVeryShortDrivesWithABigTurn() throws InterruptedException {
        double[][] spots = {{57.56, 30.09, 90}, {57.56, 28, -20}};
        spot = spots[0];
        startOnTheWayToTheSpot(57.56, 28, 0);
        for (int drive = 1; drive <= 6; drive++) {
            sim.run(0.1);
            assertTrue("drive " + drive, sim.runUntil(() -> !"driving to the shooting spot".equals(sim.shown("doing")), 5));
            spot = spots[drive % 2];
        }
    }

    @Test
    public void goesStraightOnToTheBallRightBehindAnother() throws InterruptedException {
        sensors.ballModelSeconds = 0.1; // a slower one may miss the second ball, and then the robot has to look round for it
        start(75, 30, 0);
        putBalls(new double[][] {{105, 30}, {114, 30}}); // when it stops at the first, the second is too near for the camera to see

        assertTrue("it takes the first", sim.runUntil(() -> world.picked == 1, 10));
        assertTrue("and then the other", sim.runUntil(() -> world.picked == 2, 3));
    }

    @Test
    public void turnsRoundWhenItIsAlreadyExactlyOnTheSpot() throws InterruptedException {
        spot = new double[] {57.56, 30.09, 90};
        sim.pinpoint.shaking = 0;
        startOnTheWayToTheSpot(57.56, 30.09, 0);

        assertTrue("it faces the hive", sim.runUntil(() -> Math.abs(Math.toDegrees(sim.pose().heading()) - 90) < 10, 6));
    }

    @Test
    public void givesUpAfterThreeBumpsAtASpotWhereItCannotTurn() throws InterruptedException {
        spot = new double[] {57.56, 30.09, 90};
        startOnTheWayToTheSpot(84, 30, 0);
        drivetrain.unknownObstacle = new double[] {40, 18, 95, 21.7}; // alongside, as another robot
        sim.pinpoint.shaking = 1.5;
        int[] bumps = {0};
        String[] before = {""};

        assertTrue("it says so", sim.runUntil(() -> {
            bumps[0] += ElementVisionTest.BACKING_OFF.equals(sim.shown("doing")) && !before[0].equals(sim.shown("doing")) ? 1 : 0;
            before[0] = sim.shown("doing");
            return ElementVisionTest.BLOCKED.equals(before[0]);
        }, 20));

        assertEquals("bumps", 3, bumps[0]);
    }

    @Test
    public void makesRoomBesideAFlowerBeforeItTurnsToLook() throws InterruptedException {
        start(12.8, 51.9, 307); // the flower is on x 0 to 3.8, y 43.65 to 50.35
        putBalls(new double[0][]);

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 350, 15));

        assertNeverPushed();
    }

    @Test
    public void makesRoomBesideTheEndOfTheLegBeforeItTurnsToLook() throws InterruptedException {
        start(55.2, 42.5, 167); // it fits there at 45 degrees, but not on the way round
        putBalls(new double[0][]);

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 350, 15));

        assertNeverPushed();
    }

    @Test
    public void movesOutOfACornerToKeepLooking() throws InterruptedException {
        start(133, 133, 90);
        putBalls(new double[0][]);

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 350, 15));

        assertNeverPushed();
    }

    @Test
    public void turnsBackToABallItTurnedPast() throws InterruptedException {
        start(72, 118, 0);
        putBalls(new double[][] {{30, 118}}); // behind it, so it is turning at full speed when it sees it

        assertTrue("it takes the ball", sim.runUntil(() -> world.picked == 1, 12));
    }

    @Test
    public void goesRoundToABallBehindTheLegWhenThereIsNoOther() throws InterruptedException {
        start(72, 72, 90);
        putBalls(new double[][] {{42, 62}}); // on the far side of the leg

        assertTrue("it takes the ball", sim.runUntil(() -> world.picked == 1, 45));

        assertNeverPushed();
    }

    @Test
    public void leavesABallBehindSomethingUnknownAndTakesAnother() throws InterruptedException {
        start(72, 20, 90);
        drivetrain.unknownObstacle = new double[] {64, 50, 80, 54};
        putBalls(new double[][] {{72, 70}, {30, 20}});

        assertTrue("it takes the one it can get to", sim.runUntil(() -> world.picked == 1, 40));

        assertEquals("the other is still there", V1SimWorld.Where.FLOOR, world.balls.get(0).where);
    }

    @Test
    public void leavesABallThatSomethingKeepsItJustShortOf() throws InterruptedException {
        start(80, 70, 180);
        drivetrain.unknownObstacle = new double[] {48.6, 74, 53, 80}; // on the leg: its corner hits this 3 in before it has the ball
        putBalls(new double[][] {{50, 70}, {80, 105}});

        assertTrue("it takes the other one", sim.runUntil(() -> world.picked == 1, 20));

        assertEquals("that one is still there", V1SimWorld.Where.FLOOR, world.balls.get(0).where);
        assertTrue("pushing for " + drivetrain.touchingSeconds() + " s", drivetrain.touchingSeconds() < 2);
    }

    @Test
    public void leavesABallThatIsStillThereAfterItDroveAtIt() throws InterruptedException {
        start(80.2, 71.2, 195);
        drivetrain.unknownObstacle = new double[] {48.6, 71, 51.4, 77}; // stops it so near the ball that it believes it has it
        putBalls(new double[][] {{52.3, 63.7}, {80, 105}});

        boolean[] thoughtItWasFull = {false};

        assertTrue("it takes the other one", sim.runUntil(() -> {
            thoughtItWasFull[0] |= sim.shown("doing").contains("shoot");
            return world.picked == 1;
        }, 25));

        assertEquals("that one is still there", V1SimWorld.Where.FLOOR, world.balls.get(0).where);
        assertFalse("without going to shoot first", thoughtItWasFull[0]);
    }

    @Test
    public void takesAllOfTheBallsThatLieCloseTogether() throws InterruptedException {
        start(28, 70, 90);
        putBalls(new double[][] {{26, 100}, {29.5, 100}, {27, 103.5}, {30, 104}});

        assertTrue("it takes all four", sim.runUntil(() -> world.picked == 4, 25));
    }

    @Test
    public void takesFourBallsInARowWithoutLeavingThatPlace() throws InterruptedException {
        start(75, 30, 0);
        putBalls(new double[][] {{100, 30}, {106, 30}, {112, 30}, {118, 30}}); // each time it stops, the next is under its camera

        assertTrue("it takes all four", sim.runUntil(() -> world.picked == 4, 10));
    }

    @Test
    public void noticesWhenItIsStoppedJustShortOfTheEnd() throws InterruptedException {
        start(72, 20, 90);
        drivetrain.unknownObstacle = new double[] {64, 60.5, 80, 64}; // stops it 2 in short, over the ball
        putBalls(new double[][] {{72, 58}, {30, 20}});
        assertTrue("it takes the ball ahead", sim.runUntil(() -> world.picked == 1, 10));

        assertTrue("then the other one", sim.runUntil(() -> world.picked == 2, 20));
    }

    @Test
    public void givesUpAfterThreeBumpsInARow() throws InterruptedException {
        start(20, 20, 90);
        drivetrain.unknownObstacle = new double[] {0, 44, 90, 47}; // between it and everywhere it wants to look from
        putBalls(new double[][] {{20, 60}});

        assertTrue("it says so", sim.runUntil(() -> ElementVisionTest.BLOCKED.equals(sim.shown("doing")), 60));
    }

    @Test
    public void shootsWhatItHasWhenThereIsNothingElseToSee() throws InterruptedException {
        start(110, 110, 180);
        putBalls(new double[][] {{85, 110}, {72, 100}});
        assertTrue("it takes both", sim.runUntil(() -> world.picked == 2, 20));

        assertTrue("then shoots them", sim.runUntil(() -> world.shots == 2, 25));
    }

    @Test
    public void looksFromAnotherPlaceWhenThereIsNothingToSeeFromHere() throws InterruptedException {
        start(28, 28, 90);
        putBalls(new double[][] {{120, 120}}); // further than the camera sees

        assertTrue("it finds the ball", sim.runUntil(() -> world.picked == 1, 45));

        assertNeverPushed();
    }

    @Test
    public void doesNotKeepBumpingIntoTheSameThing() throws InterruptedException {
        start(72, 20, 90);
        drivetrain.unknownObstacle = new double[] {64, 50, 80, 54};
        putBalls(new double[][] {{72, 70}}); // the only ball, right behind it

        assertTrue("it gets the ball from another side", sim.runUntil(() -> world.picked == 1, 60));

        assertTrue("pushing for " + drivetrain.touchingSeconds() + " s", drivetrain.touchingSeconds() < 4);
    }

    @Test
    public void goesToShootWhenItIsFullerThanItCounted() throws InterruptedException {
        start(110, 110, 180);
        putBalls(new double[][] {{110, 110}, {110, 110}, {85, 110}, {72, 100}, {72, 72}, {110, 30}, {72, 30}, {120, 60}});
        world.balls.get(0).where = V1SimWorld.Where.ROBOT; // two went in without being counted
        world.balls.get(1).where = V1SimWorld.Where.ROBOT;
        assertTrue("it fills up", sim.runUntil(() -> world.picked == 2, 20));

        assertTrue("it shoots", sim.runUntil(() -> world.shots > 0, 30));

        assertTrue("until it is really empty", sim.runUntil(() -> world.shots == 4, 5));
    }

    @Test
    public void itsTurretIsOnTheHiveWhenItGetsToTheShootingSpot() throws InterruptedException {
        start(115, 110, 270);
        putBalls(new double[][] {{115, 82}, {115, 76}, {115, 70}, {115, 60}});
        world.setFarSideUp(false); // so it shoots from (57.56, 30.09), facing 90 degrees: half a turn away
        assertTrue("it fills up", sim.runUntil(() -> world.picked == 4, 25));

        assertTrue("it gets there", sim.runUntil(() -> "shooting at the hive".equals(sim.shown("doing")), 15));

        assertEquals("degrees off, as the robot rolls on a little", 0, turretOffDegrees(), 25);
        assertTrue("it shoots all four", sim.runUntil(() -> world.shots == 4, 4));
        sim.run(2);
        assertEquals("and none is wasted", 4, world.scored);
    }

    @Test
    public void waitsForASlowTurretInsteadOfGivingUp() throws InterruptedException {
        start(75, 30, 0);
        putBalls(new double[][] {{100, 30}, {106, 30}, {112, 30}, {118, 30}});
        world.setFarSideUp(false);
        sim.gamepad.a = false;
        assertTrue("its turret finds the hive behind it", sim.runUntil(() -> "true".equals(sim.shown("turret on the hive")), 15));
        sensors.turretDegreesPerSecond = 100; // the real one's speed is not known; this one takes 10 s to face forward again
        sim.gamepad.a = true;
        assertTrue("it fills up", sim.runUntil(() -> world.picked == 4, 20));

        sim.runUntil(() -> world.shots == 4 || sim.shown("doing").startsWith("CANNOT"), 30);

        assertEquals(4, world.shots);
        sim.run(2);
        assertEquals("and they go in", 4, world.scored);
    }

    private void assertHasTheBallItDrivesAt() throws InterruptedException {
        V1SimWorld.Ball ball = world.balls.get(0);
        assertTrue("it gets there", sim.runUntil(() -> PickupGeometry.isTaken(sim.pose(), new double[] {ball.x, ball.y}), 30));
        sim.run(0.5);
        assertEquals("and has it", 1, world.picked);
    }

    /** How far the turret points to the side of the hive's raised cell. */
    private double turretOffDegrees() {
        Pose robot = sim.pose();
        double[] cell = world.upCell();
        double toCell = Math.atan2(cell[1] - robot.y(), cell[0] - robot.x());
        return PickupGeometry.headingChangeDegrees(toCell, robot.heading() + sensors.turretRadians());
    }

    /** A touch as it comes to rest is fine. */
    private void assertNeverPushed() {
        assertEquals("seconds spent pushing against something", 0, drivetrain.touchingSeconds(), 0.25);
    }

    /** Holding A with somewhere to drive to, as when it is full, and no balls about. */
    private void startOnTheWayToTheSpot(double x, double y, double headingDegrees) {
        start(new Robot(sensors.camera, x, y, headingDegrees, RobotConfig.AllianceColor.RED) {
            @Override
            protected Pose destination(Pose here) {
                return poseFactory.of(spot[0], spot[1], spot[2]);
            }
        });
        putBalls(new double[0][]);
    }
}
