package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/**
 * Aims the turret at OUR alliance's HIVE, from the Limelight on the turret. While the Limelight sees our hive's
 * tags (red 30-37, blue 38-45) the turret follows them, as LimelightHiveLock does. When it has not seen one for
 * holdSeconds the turret aims from the odometry instead, which also swings the hive back into the Limelight's
 * view. There is no blind sweep: the odometry always knows roughly where the hive is.
 */
@Configurable
public class HiveAim {
    public static double holdSeconds = 0.5;     // keep following the Limelight this long after the last tag
    public static double maxTravelSeconds = 2;  // ...or this long while still turning to the last tag
    public static boolean imageFlipped = false; // true if the Limelight is mounted upside down

    public enum Source { LIMELIGHT, ODOMETRY }

    private final Turret turret;
    private final RobotConfig.AllianceColor alliance;
    private double lastTagSeconds = Double.NEGATIVE_INFINITY;
    private Source source = Source.ODOMETRY;
    private double lastTurnDegrees = Double.NaN;

    public HiveAim(Turret turret, RobotConfig.AllianceColor alliance) {
        this.turret = turret;
        this.alliance = alliance;
    }

    /** True for the tags on our alliance's hive. */
    public static boolean isOurHiveTag(int id, RobotConfig.AllianceColor alliance) {
        return alliance == RobotConfig.AllianceColor.RED ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
    }

    /** True for the tags on the park side of our hive (HiveVision: red 30-33, blue 38-41). */
    static boolean isParkSideTag(int id, RobotConfig.AllianceColor alliance) {
        return alliance == RobotConfig.AllianceColor.RED ? id >= 30 && id <= 33 : id >= 38 && id <= 41;
    }

    /**
     * Turn angle, degrees right positive, from the turret's facing to our hive: the area-weighted average
     * over our hive's tags in the frame (RedHiveTags.turnDegrees, for the camera's tilt). NaN if none.
     */
    public static double hiveTurnDegrees(List<LLResultTypes.FiducialResult> tags, RobotConfig.AllianceColor alliance,
                                         double pitchDegrees, boolean flipped) {
        if (tags == null) {
            return Double.NaN;
        }
        double flip = flipped ? -1 : 1;
        double weighted = 0;
        double total = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag == null || !isOurHiveTag(tag.getFiducialId(), alliance)) {
                continue;
            }
            double weight = Math.max(tag.getTargetArea(), 1e-6);
            weighted += weight * RedHiveTags.turnDegrees(flip * tag.getTargetXDegrees(), flip * tag.getTargetYDegrees(), pitchDegrees);
            total += weight;
        }
        return total > 0 ? weighted / total : Double.NaN;
    }

    /**
     * One loop. newFrameTags: the tags of a NEW Limelight frame, or null if there is none. frameAgeSeconds:
     * how old that frame's picture is. odometryTicks: the turret position toward our hive from the odometry
     * (Turret.ticksToward). Returns true when the turret is on the hive.
     */
    public boolean update(List<LLResultTypes.FiducialResult> newFrameTags, double frameAgeSeconds,
                          double odometryTicks, double nowSeconds) {
        double turn = hiveTurnDegrees(newFrameTags, alliance, Turret.llCameraPitchDegrees, imageFlipped);
        lastTurnDegrees = turn;
        if (!Double.isNaN(turn)) {
            lastTagSeconds = nowSeconds;
        }
        double sinceTag = nowSeconds - lastTagSeconds;
        boolean stillTurning = !Double.isNaN(turret.getLimelightTargetTicks()) && !turret.isLimelightSettled();
        if (sinceTag < holdSeconds || (stillTurning && sinceTag < maxTravelSeconds)) {
            source = Source.LIMELIGHT;
            boolean locked = turret.aimWithLimelight(turn, frameAgeSeconds);
            return locked && !turret.limelightTargetOutOfReach();
        }
        source = Source.ODOMETRY;
        turret.clearLimelightTarget();
        return turret.aimAtTicks(odometryTicks) && Turret.isReachable(odometryTicks);
    }

    /**
     * One loop on the way to where the robot will shoot from: turns the turret to where our hive will be from
     * there (ticksFromThere), so it doesn't chase the hive while the robot turns.
     */
    public void turnAhead(double ticksFromThere) {
        reset(); // the last tag's direction was from here, not from there
        turret.aimAtTicks(ticksFromThere);
    }

    public Source getSource() {
        return source;
    }

    /** Turn to our hive from the last frame, degrees right positive; NaN if none. */
    public double getLastTurnDegrees() {
        return lastTurnDegrees;
    }

    /** Start fresh (the driver let go): forget the Limelight target. */
    public void reset() {
        turret.clearLimelightTarget();
        lastTagSeconds = Double.NEGATIVE_INFINITY;
        source = Source.ODOMETRY;
    }
}
