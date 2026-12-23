package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Before;
import org.junit.Test;

/** The simulated robot has to drive and stop the way the real one did when the team ran the Pedro tuner on it. */
public class V1SimDrivetrainTest {
    private static final double STEP_SECONDS = 0.01;
    private static final double CLOSE_ENOUGH = 0.15; // of the measured distance
    // As the tuner put them in Constants:
    private static final double COAST = 0.014739320169018988; // power for each inch a second
    private static final double FORWARD_GAIN = 0.43610307981469937;
    private static final double STRAFE_GAIN = 1.1164748968088647;
    private static final double ALPHA = 10.2; // in the tuner

    private final V1SimDrivetrain drivetrain = new V1SimDrivetrain(PickupSimulation.drivetrainConfig());
    private final SimHardwareMap hardwareMap = new SimHardwareMap();

    @Before
    public void setUp() {
        hardwareMap.register(drivetrain);
        standStill();
    }

    @Test
    public void stopsTurningAsTheTunerMeasured() {
        Vector2D measured = Constants.foresightConfig.headingBrakeCoefficients.get();
        power(0, 0, 0.35); // as when it looks for a ball
        roll(1);
        double speed = Math.abs(drivetrain.getVelocity().theta);

        power(0, 0, 0);

        assertStopsWithin(measured.x() * speed + measured.y() * speed * speed, roll(2)[1]);
    }

    @Test
    public void stopsDrivingAsTheTunerMeasured() {
        assertBrakesAsMeasured(0.4, 0, 0);
        assertBrakesAsMeasured(0, 0.4, 1);
    }

    @Test
    public void drivesAsFastAsTheTunerMeasured() {
        assertEquals(Constants.foresightConfig.maxAchievableForwardVelocity.get(), speedAfter(1.2, 1, 0), 4);
        assertEquals(Constants.foresightConfig.maxAchievableStrafeVelocity.get(), speedAfter(2, 0, 1), 4);
        double ballSpeed = ElementVisionTest.BALL_SPEED_INCHES_PER_SECOND;
        assertEquals("at part power", ballSpeed, speedAfter(1.2, ballSpeed * COAST, 0), 2.5);
    }

    @Test
    public void speedsUpAsTheTunerMeasured() {
        // The tuner's own sum: gain = tau * alpha * alpha / K, at power 0.4, where the speed goes to 0.4 K and is 63 % there after tau
        double forwardK = speedAfter(1.2, 0.4, 0) / 0.4;
        assertEquals(0.632 * 0.4 * forwardK, speedAfter(FORWARD_GAIN * forwardK / (ALPHA * ALPHA), 0.4, 0), 2);
        double strafeK = speedAfter(2, 0, 0.4) / 0.4;
        assertEquals(0.632 * 0.4 * strafeK, speedAfter(STRAFE_GAIN * strafeK / (ALPHA * ALPHA), 0, 0.4), 2);
    }

    @Test
    public void drivesDiagonallyAtPartPower() {
        assertTrue(speedAfter(1, 0.25, 0.25) > 10); // FTCodeSim's own stands still at this
    }

    @Test
    public void standsStillAtVeryLittlePower() {
        assertEquals(0, speedAfter(1, 0.03, 0), 0);
    }

    private double speedAfter(double seconds, double forward, double left) {
        standStill();
        power(forward, left, 0);
        roll(seconds);
        return speed();
    }

    /** With 80 inches of open floor ahead and to its left. */
    private void standStill() {
        drivetrain.reset();
        drivetrain.setPosition(new MotionVector(125, 20, Math.PI / 2));
    }

    private void assertBrakesAsMeasured(double forward, double left, int direction) {
        Matrix linear = Constants.foresightConfig.linearBrakeCoefficients.get();
        Matrix quadratic = Constants.foresightConfig.quadraticBrakeCoefficients.get();
        double speed = speedAfter(0.7, forward, left);

        power(0, 0, 0);

        assertStopsWithin(linear.get(direction, direction) * speed + quadratic.get(direction, direction) * speed * speed, roll(2)[0]);
    }

    private static void assertStopsWithin(double measured, double simulated) {
        assertEquals("how far it rolls on", measured, simulated, CLOSE_ENOUGH * measured);
    }

    /** Lets time pass; returns how far it drove and turned meanwhile, inches and radians. */
    private double[] roll(double seconds) {
        double driven = 0;
        double turned = 0;
        for (double t = 0; t < seconds; t += STEP_SECONDS) {
            drivetrain.update(STEP_SECONDS);
            driven += speed() * STEP_SECONDS;
            turned += Math.abs(drivetrain.getVelocity().theta) * STEP_SECONDS;
        }
        return new double[] {driven, turned};
    }

    private double speed() {
        return Math.hypot(drivetrain.getVelocity().x, drivetrain.getVelocity().y);
    }

    private void power(double forward, double left, double turn) {
        hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT_MOTOR_NAME).setPower(forward - left - turn);
        hardwareMap.get(DcMotor.class, RobotConfig.FRONT_RIGHT_MOTOR_NAME).setPower(forward + left + turn);
        hardwareMap.get(DcMotor.class, RobotConfig.BACK_LEFT_MOTOR_NAME).setPower(forward + left - turn);
        hardwareMap.get(DcMotor.class, RobotConfig.BACK_RIGHT_MOTOR_NAME).setPower(forward - left + turn);
    }
}
