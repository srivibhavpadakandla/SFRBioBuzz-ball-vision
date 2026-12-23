package org.firstinspires.ftc.teamcode.robot.helperClasses;

/** Works out how long auto can keep collecting and still drive back, shoot and park. */
public final class AutoBudget {
    private final double autoSeconds;
    private final double shootSeconds;
    private final double spareSeconds;
    private final double inchesPerSecond;

    public AutoBudget(double autoSeconds, double shootSeconds, double spareSeconds, double inchesPerSecond) {
        this.autoSeconds = autoSeconds;
        this.shootSeconds = shootSeconds;
        this.spareSeconds = spareSeconds;
        this.inchesPerSecond = inchesPerSecond;
    }

    /** Seconds until the robot has to be back at its shooting spot. Negative when it's too late. */
    public double untilShooting(double elapsed, double shootToParkInches) {
        return autoSeconds - elapsed - shootSeconds - spareSeconds - shootToParkInches / inchesPerSecond;
    }

    /** True once the robot has only enough time left to drive back, shoot and park. */
    public boolean mustGoBack(double elapsed, double toShootInches, double shootToParkInches) {
        return toShootInches / inchesPerSecond >= untilShooting(elapsed, shootToParkInches);
    }
}
