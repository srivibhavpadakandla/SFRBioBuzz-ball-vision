package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.when;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;

/** Runs Element Vision Test in the simulator. It starts at (72, 72) facing up the field (+y). */
public class BallPickupSimulationTest {
    private static final String WAITING = "waiting (hold A to find a ball)";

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
                sim.runUntil(() -> sim.turnedDegrees > turnedBefore + 300, 20));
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
    public void drivesOnToANearBallThatIsNotInViewAnyMore() throws InterruptedException {
        start(72, 72);
        theCameraSees(0, 7);
        sim.gamepad.a = true;
        sim.run(0.05);
        theCameraSeesNothing(); // the camera's view may begin a little farther than we think

        assertTrue(sim.runUntil(() -> sim.pose().y() > 72 + 10, 3));
    }

    @Test
    public void stopsForAFarBallThatIsNotInViewAnyMore() throws InterruptedException {
        start(72, 72);
        theCameraSees(0, 30);
        sim.gamepad.a = true;
        sim.run(0.05);
        theCameraSeesNothing();

        assertFalse(sim.runUntil(() -> sim.pose().y() > 72 + 5, 3));
    }

    @Test
    public void keepsLookingFromOnePlaceAfterAnotherWhenThereIsNoBall() throws InterruptedException {
        start(72, 72);
        sim.gamepad.a = true;

        for (int place = 1; place <= 3; place++) {
            assertTrue("it looks round", sim.runUntil(() -> "turning to look for a ball".equals(sim.shown("doing")), 10));
            assertTrue("then goes elsewhere", sim.runUntil(() -> ElementVisionTest.LOOKING_ELSEWHERE.equals(sim.shown("doing")), 10));
        }
    }

    @Test
    public void standsStillAndSaysSoWhenTheCameraStops() throws InterruptedException {
        start(72, 72);
        sim.gamepad.a = true;
        sim.run(1);

        sim.cameraIsDead = true;

        assertTrue("it says so", sim.runUntil(() -> ElementVisionTest.NO_PICTURES.equals(sim.shown("doing")), 8));
        assertStaysPut();
        sim.cameraIsDead = false;
        assertTrue("it goes on when the camera does", sim.runUntil(() -> "turning to look for a ball".equals(sim.shown("doing")), 1));
    }

    @Test
    public void standsStillUntilTheFirstPicture() throws InterruptedException {
        sim.cameraIsDead = true;
        start(72, 72);
        sim.gamepad.a = true;

        sim.run(0.5);

        assertEquals(ElementVisionTest.NO_PICTURES, sim.shown("doing"));
        assertStaysPut();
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
    public void leavesABallAloneThatIsSeenBeyondTheWall() throws InterruptedException {
        start(72, 115);
        sim.putBallAt(72, 150);
        sim.gamepad.a = true;

        assertTrue("it looks for another", sim.runUntil(() -> sim.turnedDegrees > 300, 25));

        assertEquals("without driving at the wall", 115, sim.pose().y(), 2);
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

    private void theCameraSees(double tx, double ahead) {
        when(sim.camera.getPollenSeen()).thenReturn(Collections.singletonList(new double[] {tx, ahead}));
    }

    private void theCameraSeesNothing() {
        when(sim.camera.getPollenSeen()).thenReturn(Collections.emptyList());
    }

    private void assertStaysPut() throws InterruptedException {
        sim.run(0.5); // time to come to rest
        Pose before = sim.pose();
        sim.run(1);
        Pose after = sim.pose();
        assertEquals("standing still", 0, Math.hypot(after.x() - before.x(), after.y() - before.y()), 0.3);
        assertEquals("not turning", 0, PickupGeometry.headingChangeDegrees(before.heading(), after.heading()), 2);
    }
}
