package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.auto.FullAutoRed;
import org.firstinspires.ftc.teamcode.robot.BallVision;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.teleop.CompTeleOpBase;
import org.firstinspires.ftc.teamcode.teleop.CompTeleopRed;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.function.Consumer;

/** The match op modes on the simulated robot: they start and stop there, and the ball assist leaves the team's buttons alone. */
public class CompetitionOpModesSimulationTest {
    private static final double[] START = {30, 110, 0}; // x, y, heading in degrees, with open floor ahead
    private static final double[] PARK = {10.3886, 97.2314}; // parkPtRed
    private static final double INTAKE_REACH = 7.6;

    private final V1SimSensors sensors = new V1SimSensors();
    private final PickupSimulation sim =
            new PickupSimulation(new V1SimDrivetrain(PickupSimulation.drivetrainConfig()), sensors.camera);

    @Before
    public void setUp() {
        sensors.register(sim.hardwareMap);
        sensors.reset();
        new DataStorage().updatePoseStoragePose(PoseFactory.degrees().of(START[0], START[1], START[2]));
        new DataStorage().updateStorageCount(0); // the op mode of another test can have left it full
    }

    @After
    public void tearDown() {
        new DataStorage().clearPoseStoragePose();
        new DataStorage().updateStorageCount(0);
        Scheduler.reset();
    }

    @Test
    public void theTeleopStartsAndStopsWithoutAWebcam() throws Exception {
        CompTeleopRed teleop = new CompTeleopRed();

        sim.start(teleop);
        sim.run(0.5);
        teleop.stop();

        assertTrue("says why there's no assist: " + assistStatus(), assistStatus().contains("not plugged in"));
    }

    @Test
    public void fullAutoStartsAndStops() throws Exception {
        FullAutoRed auto = new FullAutoRed();

        sim.start(auto);
        sim.run(0.5);
        auto.stop();
    }

    @Test
    public void theIntakeTriggerDoesNotDriveToABall() throws Exception {
        sim.start(teleopThatSees(62, 110));

        press(buttons -> buttons.right_trigger = 1);
        sim.run(1);

        assertTrue("intake on", sim.intakePower() > 0);
        assertEquals("stayed where it was", 0, distanceTo(START[0], START[1]), 1);
    }

    @Test
    public void dPadUpDrivesToTheBallWithTheIntakeOn() throws Exception {
        sim.start(teleopThatSees(62, 110));

        press(buttons -> buttons.dpad_up = true);
        boolean isThere = sim.runUntil(() -> distanceTo(62 - INTAKE_REACH, 110) < 2, 8);

        assertTrue("reached the ball, got to " + sim.pose(), isThere);
        assertTrue("intake on", sim.intakePower() > 0);
    }

    @Test
    public void aTurnsTowardTheBall() throws Exception {
        sim.start(teleopThatSees(START[0] + 30, START[1] + 17)); // 30 degrees to the left

        press(buttons -> buttons.a = true);
        boolean isTurned = sim.runUntil(() -> Math.toDegrees(sim.pose().heading()) > 18, 6);

        assertTrue("turned left to " + Math.toDegrees(sim.pose().heading()), isTurned);
        assertEquals("without driving off", 0, distanceTo(START[0], START[1]), 3);
    }

    @Test
    public void lettingGoOfTheAssistDoesNotStopTheWayToPark() throws Exception {
        sim.start(teleopThatSees(62, 110));
        press(buttons -> buttons.dpad_up = true);
        sim.run(0.5);

        press(buttons -> buttons.dpad_up = buttons.y = true);
        sim.run(0.05);
        press(buttons -> { });
        boolean isParked = sim.runUntil(() -> distanceTo(PARK[0], PARK[1]) < 3, 10);

        assertTrue("parked, got to " + sim.pose(), isParked);
    }

    /** The teleop with a camera that has seen one ball, here. */
    private static CompTeleOpBase teleopThatSees(double x, double y) {
        BallVision vision = mock(BallVision.class);
        when(vision.balls()).thenReturn(Collections.singletonList(new BallMap.Ball(1, x, y)));
        return new CompTeleOpBase(RobotConfig.AllianceColor.RED) {
            @Override
            protected BallVision openBallVision() {
                return vision;
            }
        };
    }

    private void press(Consumer<Gamepad> buttons) {
        Gamepad now = new Gamepad();
        buttons.accept(now);
        sim.gamepad.copy(now); // this is what tells the op mode a button was just pressed
    }

    private String assistStatus() {
        return sim.shown("Ball assist (A turn, D-pad up drive)");
    }

    private double distanceTo(double x, double y) {
        Pose pose = sim.pose();
        return Math.hypot(pose.x() - x, pose.y() - y);
    }
}
