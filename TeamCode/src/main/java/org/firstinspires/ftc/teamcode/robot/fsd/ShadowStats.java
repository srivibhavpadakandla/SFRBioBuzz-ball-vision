package org.firstinspires.ftc.teamcode.robot.fsd;

import java.util.Locale;

/**
 * Shadow mode: while the driver drives, the network runs too but drives nothing. This counts how
 * often it agrees with the driver, so the team can see if it is ready before trusting it.
 */
public class ShadowStats {
    /** Only judge direction when the driver is really moving, inches per second. */
    public static final double MOVING_IN_S = 8;
    /** A network move shorter than this, inches, has no clear direction. */
    public static final double MIN_MOVE_IN = 3;

    private int samples;
    private int intakeAgree;
    private int shootAgree;
    private int directionSamples;
    private double directionErrorSumDeg;

    /**
     * @param driverVx field velocity the driver is making, inches per second
     * @param network the network's action for this moment
     */
    public void add(WorldState w, DriveAction network, double driverVx, double driverVy,
                    boolean driverIntake, boolean driverShoot) {
        samples++;
        if (network.intake == driverIntake) {
            intakeAgree++;
        }
        if (network.shoot == driverShoot) {
            shootAgree++;
        }
        double nx = network.targetX - w.x;
        double ny = network.targetY - w.y;
        if (Math.hypot(driverVx, driverVy) >= MOVING_IN_S && Math.hypot(nx, ny) >= MIN_MOVE_IN) {
            double diff = Math.atan2(ny, nx) - Math.atan2(driverVy, driverVx);
            directionErrorSumDeg += Math.abs(Math.toDegrees(Math.atan2(Math.sin(diff), Math.cos(diff))));
            directionSamples++;
        }
    }

    public double intakeAgreement() {
        return samples == 0 ? Double.NaN : (double) intakeAgree / samples;
    }

    public double shootAgreement() {
        return samples == 0 ? Double.NaN : (double) shootAgree / samples;
    }

    /** Mean angle between where the network wants to go and where the driver is going. */
    public double meanDirectionErrorDeg() {
        return directionSamples == 0 ? Double.NaN : directionErrorSumDeg / directionSamples;
    }

    public String summary() {
        if (samples == 0) {
            return "no samples yet";
        }
        return String.format(Locale.US, "agrees: intake %.0f%%, shoot %.0f%%, direction off by %.0f deg",
                100 * intakeAgreement(), 100 * shootAgreement(), meanDirectionErrorDeg());
    }
}
