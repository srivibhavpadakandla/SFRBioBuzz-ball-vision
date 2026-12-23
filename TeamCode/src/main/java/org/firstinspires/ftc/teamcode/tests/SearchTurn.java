package org.firstinspires.ftc.teamcode.tests;

/** The turn on the spot, to the left, to look for a ball: how far round it has got. */
final class SearchTurn {
    static final double POWER = 0.35; // was 0.25
    private static final double SEEN_DEGREES = 18; // a ball just in front of the intake is in view for this much of the turn

    private double headingRadians = Double.NaN; // at the last update
    private double turnedDegrees = 0; // to the left, since it started

    void reset() {
        headingRadians = Double.NaN;
        turnedDegrees = 0;
    }

    /** Every loop while looking for a ball. */
    void update(double headingRadiansNow) {
        if (hasStarted()) {
            turnedDegrees += PickupGeometry.headingChangeDegrees(headingRadians, headingRadiansNow);
        }
        headingRadians = headingRadiansNow;
    }

    boolean hasStarted() {
        return !Double.isNaN(headingRadians);
    }

    boolean isAllRound() {
        return turnedDegrees >= 360;
    }

    /**
     * The power to look for a ball with. The model needs a while for each picture, so a robot that turns
     * further than SEEN_DEGREES meanwhile could miss a ball that was only in view in between.
     * @param degreesSincePicture how far it has turned since the picture the model is busy with was taken
     */
    static double power(double degreesSincePicture) {
        double left = (SEEN_DEGREES - degreesSincePicture) / (SEEN_DEGREES / 2);
        return POWER * Math.max(0, Math.min(1, left));
    }
}
