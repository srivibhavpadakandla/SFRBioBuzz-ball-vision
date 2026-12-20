package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Runs Element Vision Test in the simulator. It starts at (72, 72) facing up the field (+y). */
public class BallPickupSimulationTest {
    private static final String WAITING = "waiting (hold A to find a ball)";
    private static final String BLOCKED = ElementVisionTest.BLOCKED;

    private final PickupSimulation sim = new PickupSimulation();
    private ElementVisionTest opMode;
    private double usualMaxVelocity;

    @Before
    public void setUp() {
        usualMaxVelocity = Constants.foresightConfig.maxVelocityConstraint.get();
    }

    @After
    public void tearDown() {
        opMode.stop();
        assertEquals("stop() puts Pedro's speed limit back", usualMaxVelocity,
                Constants.foresightConfig.maxVelocityConstraint.get(), 0);
    }

    @Test
    public void drivesTheIntakeOverABallAheadThenLooksForAnother() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72, 72 + 40);
        sim.gamepad.a = true;

        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 15));
        assertTrue("the intake was running when it did", sim.collectedWithIntakeOn);
        double turnedBefore = sim.turnedDegrees;
        assertTrue("with the ball taken in it turns to look for the next",
                sim.runUntil(() -> sim.turnedDegrees > turnedBefore + 360, 20));
        assertEquals("turning to look for a ball", sim.shown("doing"));
        assertEquals("the intake is off again", 0, sim.intakePower(), 0);
    }

    @Test
    public void turnsToFindABallBehindItThenPicksItUp() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72 - 30, 72 - 30);
        sim.gamepad.a = true;

        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 30));
        assertTrue("the intake was running when it did", sim.collectedWithIntakeOn);
    }

    @Test
    public void picksUpABallOffToOneSide() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72 + 12, 72 + 45); // about 19 degrees right of the camera
        sim.gamepad.a = true;

        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 15));
        assertEquals("it never had to search", 0, sim.turnedDegrees, 30);
    }

    @Test
    public void keepsTurningToLookWhenThereIsNoBall() throws InterruptedException {
        start(72, 72);
        sim.gamepad.a = true;

        assertTrue(sim.runUntil(() -> sim.turnedDegrees > 400, 25));
        assertEquals("turning to look for a ball", sim.shown("doing"));
    }

    @Test
    public void stopsWhenAIsLetGoPartWayToTheBall() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72, 72 + 60);
        sim.gamepad.a = true;
        assertTrue("it set off", sim.runUntil(() -> sim.pose().y() > 72 + 10, 10));

        sim.gamepad.a = false;
        sim.run(1.5);

        assertEquals(WAITING, sim.shown("doing"));
        assertFalse("well short of the ball", sim.collected);
        assertStaysPut();
    }

    @Test
    public void stopsWhenTheDriverTouchesAStick() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72, 72 + 60);
        sim.gamepad.a = true;
        assertTrue("it set off", sim.runUntil(() -> sim.pose().y() > 72 + 10, 10));

        sim.gamepad.right_stick_x = 0.5f; // A is still held
        sim.run(0.5);

        assertEquals("driver", sim.shown("doing"));
        assertFalse("Pedro has let go", Drivetrain.follower.isBusy());
    }

    @Test
    public void doesNothingUntilAIsHeld() throws InterruptedException {
        start(72, 72);
        sim.putBallAt(72, 72 + 40);

        sim.run(2);

        assertEquals(WAITING, sim.shown("doing"));
        assertEquals(0, Math.hypot(sim.pose().x() - 72, sim.pose().y() - 72), 0.2);
        assertEquals(0, sim.intakePower(), 0);
    }

    @Test
    public void givesUpWhenAWallIsInTheWay() throws InterruptedException {
        start(72, 128); // the wall is at 144, and the robot is 16 in long
        sim.putBallAt(72, 150); // "seen" on the far side of the wall
        sim.gamepad.a = true;

        // it backs away and tries again a few times, then gives up
        assertTrue("it says so", sim.runUntil(() -> BLOCKED.equals(sim.shown("doing")), 40));
        assertStaysPut();

        sim.gamepad.a = false;
        sim.run(0.3);
        assertEquals(WAITING, sim.shown("doing"));
    }

    @Test
    public void backsOutOfACornerAndKeepsLooking() throws InterruptedException {
        start(135.5, 135.5); // in the corner, where a 16 in square robot has no room to turn
        sim.gamepad.a = true;

        assertTrue("it backs away", sim.runUntil(() -> ElementVisionTest.BACKING_OFF.equals(sim.shown("doing")), 6));
        assertTrue("then turns to look again, or gives up after a few tries", sim.runUntil(() -> sim.turnedDegrees > 90 || BLOCKED.equals(sim.shown("doing")), 25));
    }

    private void start(double x, double y) {
        opMode = new ElementVisionTest() {
            @Override
            protected ElementVision openVision() {
                return sim.camera;
            }

            @Override
            protected Pose startPose() {
                return poseFactory.of(x, y, 90);
            }
        };
        sim.start(opMode);
    }

    private void assertStaysPut() throws InterruptedException {
        sim.run(0.5); // time to come to rest
        Pose before = sim.pose();
        sim.run(1);
        Pose after = sim.pose();
        assertEquals("standing still", 0, Math.hypot(after.x() - before.x(), after.y() - before.y()), 0.3);
        assertEquals("not turning", 0, ElementVisionTest.headingChangeDegrees(before.heading(), after.heading()), 2);
    }
}
