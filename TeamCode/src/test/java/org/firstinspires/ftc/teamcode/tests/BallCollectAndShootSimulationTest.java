package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.hardware.devices.SimTouchSensor;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Runs Ball Collect And Shoot Test in the simulator. The teleop's start spot is in a corner with no room to
 * turn, so most of these start out in the open. The simulator has no flywheel or turret worth the name, so
 * these check when the robot decides to shoot and that it cannot get stuck, not whether a shot would go in.
 */
public class BallCollectAndShootSimulationTest {
    private static final String SHOOTING = "shooting at the hive";
    private static final String CANNOT_SHOOT = "CANNOT SHOOT: flywheel or turret not ready (let go of A)";

    private final PickupSimulation sim = new PickupSimulation();
    private final DigitalChannel queueBeam = mock(DigitalChannel.class);
    private final DigitalChannel exitBeam = mock(DigitalChannel.class);
    private boolean ballIsPassingTheQueueBeam;
    private BallCollectAndShootTest opMode;

    @Before
    public void registerShooterHardware() {
        sim.hardwareMap.register(RobotConfig.INTAKE_MOTOR, new SimMotor(435, 384.5, sim.hardwareMap.getVoltageSensor()) {
            @Override
            public int getCurrentPosition() {
                return 0; // the turret's encoder is plugged into this port, and here the turret never turns
            }
        });
        sim.hardwareMap.register(RobotConfig.TURRET_SERVO_1, mock(CRServo.class));
        sim.hardwareMap.register(RobotConfig.TURRET_SERVO_2, mock(CRServo.class));
        sim.hardwareMap.register(RobotConfig.TURRET_HALL, new SimTouchSensor());
        sim.hardwareMap.register(RobotConfig.LIGHT, mock(ServoImplEx.class));
        sim.hardwareMap.register(RobotConfig.LIMELIGHT, mock(Limelight3A.class));
        when(queueBeam.getState()).thenAnswer(call -> !ballIsPassingTheQueueBeam); // a beam reads false when broken
        when(exitBeam.getState()).thenReturn(true);
        sim.hardwareMap.register(RobotConfig.INTAKE_QUEUE_BEAM, queueBeam);
        sim.hardwareMap.register(RobotConfig.POLLEN_EXIT_BEAM, exitBeam);
    }

    private void startInTheOpen() {
        opMode = new BallCollectAndShootTest() {
            @Override
            protected ElementVision openVision() {
                return sim.camera;
            }

            @Override
            protected Pose startPose() {
                return poseFactory.of(110, 110, 0);
            }
        };
        sim.start(opMode);
    }

    @After
    public void tearDown() {
        opMode.stop();
    }

    @Test
    public void startsWhereTheTeleopDoesAndMovesOutOfTheCornerToLook() throws InterruptedException {
        opMode = new BallCollectAndShootTest() {
            @Override
            protected ElementVision openVision() {
                return sim.camera;
            }
        };
        sim.start(opMode);
        assertEquals(132.75, sim.pose().x(), 0.01);
        assertEquals(133, sim.pose().y(), 0.01);
        sim.gamepad.a = true;

        assertTrue("it looks all the way round", sim.runUntil(() -> sim.turnedDegrees > 355, 15)); // then it goes elsewhere
    }

    @Test
    public void looksForABallWhileItHasNoneInside() throws InterruptedException {
        startInTheOpen();
        sim.gamepad.a = true;

        sim.run(1.5);

        assertEquals("turning to look for a ball", sim.shown("doing"));
        assertEquals("0", sim.shown("balls inside"));
        assertEquals("no", sim.shown("shooting"));
    }

    @Test
    public void standsStillToShootOnceABallIsInsideAndNeverGetsStuckThere() throws InterruptedException {
        startInTheOpen();
        sim.putBallAt(110 - 40, 110);
        sim.gamepad.a = true;
        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 30));

        ballIsPassingTheQueueBeam = true;
        sim.run(0.2);
        ballIsPassingTheQueueBeam = false;

        assertTrue("the ball is counted", sim.runUntil(() -> "1".equals(sim.shown("balls inside")), 3));
        assertTrue("it stops to shoot", sim.runUntil(() -> SHOOTING.equals(sim.shown("doing")), 10));
        assertStaysPut();
        assertTrue("it either shoots itself empty or gives up, within a few seconds", sim.runUntil(
                () -> "0".equals(sim.shown("balls inside")) || CANNOT_SHOOT.equals(sim.shown("doing")), 8));
    }

    @Test
    public void stopsShootingWhenAIsLetGo() throws InterruptedException {
        startInTheOpen();
        sim.putBallAt(110 - 40, 110);
        sim.gamepad.a = true;
        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 30));
        ballIsPassingTheQueueBeam = true;
        sim.run(0.2);
        ballIsPassingTheQueueBeam = false;
        assertTrue("it stops to shoot", sim.runUntil(() -> SHOOTING.equals(sim.shown("doing")), 10));

        sim.gamepad.a = false;
        sim.run(0.3);

        assertEquals("no", sim.shown("shooting"));
        assertEquals("waiting (hold A to find a ball)", sim.shown("doing"));
    }

    private void assertStaysPut() throws InterruptedException {
        sim.run(1); // it rolls to a stop
        Pose before = sim.pose();
        sim.run(1);
        Pose after = sim.pose();
        assertEquals("standing still", 0, Math.hypot(after.x() - before.x(), after.y() - before.y()), 0.3);
        assertEquals("not turning", 0, PickupGeometry.headingChangeDegrees(before.heading(), after.heading()), 2);
    }
}
