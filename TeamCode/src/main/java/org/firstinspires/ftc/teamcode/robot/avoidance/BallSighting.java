package org.firstinspires.ftc.teamcode.robot.avoidance;

/** One ball seen by the webcam: where it is relative to the camera, and which kind. */
public final class BallSighting {
    public final RobotSighting where;
    /** NECTAR (red or blue, 3.6 in) rather than POLLEN (yellow, 2.8 in). */
    public final boolean nectar;
    /** For NECTAR: blue rather than red. */
    public final boolean blue;

    public BallSighting(RobotSighting where, boolean nectar) {
        this(where, nectar, false);
    }

    public BallSighting(RobotSighting where, boolean nectar, boolean blue) {
        this.where = where;
        this.nectar = nectar;
        this.blue = blue;
    }
}
