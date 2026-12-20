package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.junit.Before;
import org.junit.Test;

public class TurretTest {
    private static final double TICKS_PER_DEGREE = RobotConfig.TURRET_TICKS_PER_REV / 360.0;
    private static final double MIN_SAFE = RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    private static final double MAX_SAFE = RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    private static final double TICKS_PER_LOOP_AT_FULL_POWER = 300;

    private final CRServo servo = mock(CRServo.class);
    private final DcMotorEx encoder = mock(DcMotorEx.class);
    private final TouchSensor zeroSwitch = mock(TouchSensor.class);
    private double position = 0; // where the turret really is, in ticks, counted the way Turret counts
    private double servoPower = 0;
    private boolean switchPressed = false;
    private boolean turretMoves = false;
    private Turret turret;

    @Before
    public void aTurretOnAFakeMechanism() {
        doAnswer(call -> servoPower = call.getArgument(0)).when(servo).setPower(anyDouble());
        when(encoder.getCurrentPosition()).thenAnswer(call -> (int) Math.round(-position));
        when(zeroSwitch.isPressed()).thenAnswer(call -> switchPressed);
        aimAtHeadingDegrees(0);
        turret = new Turret(servo, mock(CRServo.class), encoder, zeroSwitch);
    }

    private static void aimAtHeadingDegrees(double degrees) {
        ShooterConfig.pollenElementVelocity = new double[] {
                Math.cos(Math.toRadians(degrees)), Math.sin(Math.toRadians(degrees)), 0};
        ShooterConfig.currentRobotHeading = 0;
        ShooterConfig.currentRobotAngularVel = 0;
    }

    private void loop() {
        turret.updateTurret();
        if (turretMoves) {
            position += servoPower * TICKS_PER_LOOP_AT_FULL_POWER;
        }
    }

    private void findZeroHere() {
        switchPressed = true;
        loop();
        switchPressed = false;
    }

    /** Puts the turret somewhere and lets one loop pass, so the next loop does not see it as a sudden jump. */
    private void standStillAt(double ticks) {
        position = ticks;
        loop();
    }

    /** The start-up search runs with the switch never pressed, until it gives up. */
    private void searchAndGiveUp() {
        turretMoves = true;
        for (int i = 0; i < 2000 && turret.getTurretState() == Turret.TurretState.LOCALIZING; i++) {
            loop();
        }
        turretMoves = false;
        assertEquals(Turret.TurretState.AIMING, turret.getTurretState());
    }

    @Test
    public void aZeroFoundOnTheSwitchIsNotAGuess() {
        assertFalse("still searching", turret.isZeroAGuess());

        findZeroHere();

        assertEquals(Turret.TurretState.AIMING, turret.getTurretState());
        assertFalse(turret.isZeroAGuess());
    }

    @Test
    public void aSearchThatNeverSeesTheSwitchLeavesTheZeroAsAGuess() {
        searchAndGiveUp();

        assertTrue(turret.isZeroAGuess());
    }

    @Test
    public void aGuessedZeroIsReplacedWhenTheSwitchIsSeenTwoLoopsRunning() {
        searchAndGiveUp();
        position = 900;
        switchPressed = true;

        loop();
        assertTrue("one reading is not enough", turret.isZeroAGuess());
        loop();

        assertFalse(turret.isZeroAGuess());
        assertEquals("zero is where the switch is", 0, turret.getCurrPos(), 1e-9);
    }

    @Test
    public void oneStrayReadingOfTheSwitchDoesNotSetTheZero() {
        searchAndGiveUp();
        position = 900;
        switchPressed = true;
        loop();
        switchPressed = false;
        loop();
        loop();

        assertTrue(turret.isZeroAGuess());
        assertEquals(900, turret.getCurrPos(), 1e-9);
    }

    @Test
    public void aZeroThatWasFoundIsNeverMovedLater() {
        findZeroHere();
        position = 900;
        switchPressed = true;
        loop();
        loop();

        assertEquals(900, turret.getCurrPos(), 1e-9);
    }

    @Test
    public void reZeroingByHandIsNotAGuess() {
        searchAndGiveUp();

        turret.manualReZero();

        assertFalse(turret.isZeroAGuess());
    }

    @Test
    public void aTargetInReachIsAimedAtAsBefore() {
        findZeroHere();
        aimAtHeadingDegrees(90);
        loop();

        assertEquals(Math.round(90 * TICKS_PER_DEGREE), turret.getActiveTargetTicks(), 1e-9);
        assertTrue("turning towards it", servoPower > 0);
        assertFalse(turret.goodTurretConfig());
    }

    @Test
    public void aTargetInTheBandNoTurnReachesIsWaitedForAtTheEndOfTravelBesideIt() {
        double headingInTheGap = (MAX_SAFE / TICKS_PER_DEGREE + (MIN_SAFE / TICKS_PER_DEGREE + 360)) / 2;
        findZeroHere();
        standStillAt(MIN_SAFE + 500);
        aimAtHeadingDegrees(headingInTheGap);

        loop();

        assertEquals(MIN_SAFE, turret.getActiveTargetTicks(), 1e-9);
        assertTrue("turning towards that end", servoPower < 0);
        assertEquals(Turret.TurretState.AIMING, turret.getTurretState());

        standStillAt(MIN_SAFE + 5);
        loop();
        assertTrue("under 2 degrees off: good enough to shoot", turret.goodTurretConfig());
    }

    @Test
    public void aTargetJustInsideTheEndOfTravelIsStillAimedAtDirectly() {
        double justInside = (MIN_SAFE + 20) / TICKS_PER_DEGREE;
        findZeroHere();
        aimAtHeadingDegrees(justInside);

        loop();

        assertEquals(Math.round(justInside * TICKS_PER_DEGREE), turret.getActiveTargetTicks(), 1e-9);
    }
}
