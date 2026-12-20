package org.firstinspires.ftc.teamcode.robot.fsd;

/**
 * What to do next: where to be in {@link #HORIZON_S} seconds, which way to face, and whether to
 * run the intake or shoot. Both the scripted cycle and the network give one of these, and the
 * same code drives it, behind the same safety checks.
 */
public final class DriveAction {
    /** The network predicts where the driver would be this far ahead. */
    public static final double HORIZON_S = 1.0;
    /** Network outputs for the move are scaled by this many inches. */
    public static final double MOVE_SCALE_IN = 36;

    /** Field target, inches. */
    public final double targetX, targetY;
    /** Field heading to face, radians; NaN keeps the current heading. */
    public final double heading;
    public final boolean intake;
    public final boolean shoot;
    /** Lower the flower intake ramp (to take balls out of a FLOWER). */
    public final boolean ramp;
    /** Short name for telemetry and logs. */
    public final String why;

    public DriveAction(double targetX, double targetY, double heading, boolean intake, boolean shoot, String why) {
        this(targetX, targetY, heading, intake, shoot, false, why);
    }

    public DriveAction(double targetX, double targetY, double heading, boolean intake, boolean shoot,
                       boolean ramp, String why) {
        this.targetX = targetX;
        this.targetY = targetY;
        this.heading = heading;
        this.intake = intake;
        this.shoot = shoot;
        this.ramp = ramp;
        this.why = why;
    }

    public static DriveAction stay(WorldState w, String why) {
        return new DriveAction(w.x, w.y, Double.NaN, false, false, why);
    }
}
