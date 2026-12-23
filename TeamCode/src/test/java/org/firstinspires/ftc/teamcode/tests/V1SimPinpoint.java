package org.firstinspires.ftc.teamcode.tests;

import org.codeblooded.ftcodesim.hardware.devices.SimPinpoint;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedDrivetrain;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Random;

/**
 * FTCodeSim's Pinpoint is perfect. This one is on a robot that shakes a little, as a real one does when it drives
 * or pushes: it never reads quite the same twice, and never quite zero speed. How much is a guess.
 */
final class V1SimPinpoint extends SimPinpoint {
    private static final double INCHES = 0.02;
    private static final double INCHES_PER_SECOND = 0.2;
    private static final double DEGREES = 0.05;
    private static final double DEGREES_PER_SECOND = 1;

    private final Random random = new Random(1);
    double shaking = 1; // times as much

    V1SimPinpoint(SimulatedDrivetrain drivetrain) {
        super(drivetrain);
    }

    @Override
    public double getPosX(DistanceUnit unit) {
        return super.getPosX(unit) + unit.fromInches(shake(INCHES));
    }

    @Override
    public double getPosY(DistanceUnit unit) {
        return super.getPosY(unit) + unit.fromInches(shake(INCHES));
    }

    @Override
    public double getHeading(AngleUnit unit) {
        return super.getHeading(unit) + unit.fromDegrees(shake(DEGREES));
    }

    @Override
    public double getVelX(DistanceUnit unit) {
        return super.getVelX(unit) + unit.fromInches(shake(INCHES_PER_SECOND));
    }

    @Override
    public double getVelY(DistanceUnit unit) {
        return super.getVelY(unit) + unit.fromInches(shake(INCHES_PER_SECOND));
    }

    @Override
    public double getHeadingVelocity(UnnormalizedAngleUnit unit) {
        return super.getHeadingVelocity(unit) + unit.fromDegrees(shake(DEGREES_PER_SECOND));
    }

    private double shake(double size) {
        return random.nextGaussian() * size * shaking;
    }
}
