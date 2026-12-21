package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/**
 * Picks the red HIVE's AprilTags out of a Limelight frame and turns their tx into how far the turret
 * must turn. Only the red HIVE: every other tag is ignored.
 * <p>The Limelight sits on the turret tilted up (CAD: 62.6 degrees), so tx is NOT the turn angle on
 * its own. A tag seen at tx, ty lies along (tan tx, tan ty, 1) in the camera; tipping that back by the
 * pitch gives the flat angle the turret has to turn. Near the top of the picture it can be several
 * times tx.
 */
public final class RedHiveTags {
    /** Red HIVE tags, as HiveVision reads them: 30-33 park side, 34-37 garden side. Blue is 38-45. */
    public static final int FIRST_RED_TAG = 30;
    public static final int LAST_RED_TAG = 37;

    private RedHiveTags() {
    }

    public static boolean isRedHiveTag(int id) {
        return id >= FIRST_RED_TAG && id <= LAST_RED_TAG;
    }

    /**
     * Flat angle, degrees, right positive, from the turret's facing to a point the camera sees at
     * tx, ty (Limelight degrees: right and up positive), for a camera pitched up pitchDegrees with no roll.
     */
    public static double turnDegrees(double tx, double ty, double pitchDegrees) {
        double pitch = Math.toRadians(pitchDegrees);
        double right = Math.tan(Math.toRadians(tx));
        double up = Math.tan(Math.toRadians(ty));
        double ahead = Math.cos(pitch) - up * Math.sin(pitch);
        return Math.toDegrees(Math.atan2(right, ahead));
    }

    /**
     * Turn angle to the red HIVE from the tags in one frame: the area-weighted average over every red
     * tag seen, so the turret points at the middle of the faces it can see. NaN if no red tag.
     */
    public static double redHiveTurnDegrees(List<LLResultTypes.FiducialResult> fiducials,
                                            double pitchDegrees, boolean imageFlipped) {
        if (fiducials == null) {
            return Double.NaN;
        }
        double flip = imageFlipped ? -1 : 1;
        double weighted = 0;
        double totalWeight = 0;
        for (LLResultTypes.FiducialResult tag : fiducials) {
            if (tag == null || !isRedHiveTag(tag.getFiducialId())) {
                continue;
            }
            double tx = flip * tag.getTargetXDegrees();
            double ty = flip * tag.getTargetYDegrees();
            double weight = Math.max(tag.getTargetArea(), 1e-6);
            weighted += weight * turnDegrees(tx, ty, pitchDegrees);
            totalWeight += weight;
        }
        return totalWeight > 0 ? weighted / totalWeight : Double.NaN;
    }

    /** Red tag ids in the frame, for telemetry, e.g. "31 34"; empty if none. */
    public static String redTagIds(List<LLResultTypes.FiducialResult> fiducials) {
        StringBuilder ids = new StringBuilder();
        if (fiducials == null) {
            return "";
        }
        for (LLResultTypes.FiducialResult tag : fiducials) {
            if (tag != null && isRedHiveTag(tag.getFiducialId())) {
                ids.append(ids.length() == 0 ? "" : " ").append(tag.getFiducialId());
            }
        }
        return ids.toString();
    }
}
