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

import org.codeblooded.ftcodesim.hardware.devices.SimTouchSensor;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.After;
import org.junit.Test;

/**
 * Runs the whole version 1 op mode in the simulator: it finds a ball, picks it up, counts it and goes to
 * shoot, with the Limelight attached (this mock Limelight sees nothing, so the turret aims by odometry).
 */
public class V1VisionCollectShootSimulationTest {
    private final PickupSimulation sim = new PickupSimulation();
    private final DigitalChannel queueBeam = mock(DigitalChannel.class);
    private final DigitalChannel exitBeam = mock(DigitalChannel.class);
    private boolean ballIsPassingTheQueueBeam;
    private V1VisionCollectShoot opMode;

    private void start() throws InterruptedException {
        sim.hardwareMap.register(RobotConfig.TURRET_SERVO_1, mock(CRServo.class));
        sim.hardwareMap.register(RobotConfig.TURRET_SERVO_2, mock(CRServo.class));
        sim.hardwareMap.register(RobotConfig.TURRET_HALL, new SimTouchSensor());
        sim.hardwareMap.register(RobotConfig.LIGHT, mock(ServoImplEx.class));
        sim.hardwareMap.register(RobotConfig.LIMELIGHT, mock(Limelight3A.class));
        when(queueBeam.getState()).thenAnswer(call -> !ballIsPassingTheQueueBeam);
        when(exitBeam.getState()).thenReturn(true);
        sim.hardwareMap.register(RobotConfig.INTAKE_QUEUE_BEAM, queueBeam);
        sim.hardwareMap.register(RobotConfig.POLLEN_EXIT_BEAM, exitBeam);
        opMode = new V1VisionCollectShoot() {
            @Override
            protected ElementVision openVision() {
                return sim.camera;
            }

            @Override
            protected Pose startPose() {
                return poseFactory.of(100, 100, 0);
            }
        };
        sim.start(opMode);
    }

    @After
    public void tearDown() {
        if (opMode != null) {
            opMode.stop();
        }
    }

    @Test
    public void picksUpABallThenGoesToShootAtTheHive() throws InterruptedException {
        start();
        sim.putBallAt(100 - 40, 100);
        sim.gamepad.a = true;
        assertTrue("the intake went over the ball", sim.runUntil(() -> sim.collected, 30));

        ballIsPassingTheQueueBeam = true;
        sim.run(0.2);
        ballIsPassingTheQueueBeam = false;

        assertTrue("the ball is counted", sim.runUntil(() -> "1".equals(sim.shown("balls inside")), 3));
        assertTrue("it goes to shoot", sim.runUntil(() -> "shooting at the hive".equals(sim.shown("doing")), 15));
        assertEquals("odometry (no tag in view)", sim.shown("turret aims by"));
        assertEquals("not seen yet (using the nearer spot)", sim.shown("hive tipped"));
    }
}
