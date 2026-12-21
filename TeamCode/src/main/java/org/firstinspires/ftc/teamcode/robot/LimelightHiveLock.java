package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/**
 * One loop of the red HIVE lock: from the latest Limelight frame, aim the turret, keep going to the
 * last target while it is out of sight, or search. Used by TurretLimelightHiveLock and by the
 * simulation test, so both run the same logic.
 * <p>The turret keeps driving to the last target until it gets there, even with no tag in view (it may
 * have to go the long way round the cable limit, and the hive leaves the picture on the way). Only
 * once it has stopped and still sees no red tag for holdSeconds does it search.
 */
@Configurable
public class LimelightHiveLock {
    public static double holdSeconds = 0.5;
    public static boolean imageFlipped = false; // true if the Limelight is mounted upside down

    public enum Status {
        LOCKED,
        TURNING,
        OUT_OF_REACH,
        SEARCHING
    }

    private final Turret turret;
    private double lastUseful = Double.NEGATIVE_INFINITY;
    private double lastTurnDegrees = Double.NaN;

    public LimelightHiveLock(Turret turret) {
        this.turret = turret;
    }

    /**
     * newFrameTags: the tags of a NEW Limelight frame, or null if there is no new frame.
     * frameAgeSeconds: how old that frame's picture is. nowSeconds: any steady clock.
     */
    public Status update(List<LLResultTypes.FiducialResult> newFrameTags, double frameAgeSeconds, double nowSeconds) {
        double turn = newFrameTags == null ? Double.NaN
                : RedHiveTags.redHiveTurnDegrees(newFrameTags, Turret.llCameraPitchDegrees, imageFlipped);
        lastTurnDegrees = turn;
        if (!Double.isNaN(turn)) {
            lastUseful = nowSeconds;
        }
        boolean haveTarget = !Double.isNaN(turn) || !Double.isNaN(turret.getLimelightTargetTicks());
        if (!haveTarget || nowSeconds - lastUseful >= holdSeconds) {
            turret.searchForTarget();
            return Status.SEARCHING;
        }
        boolean locked = turret.aimWithLimelight(turn, frameAgeSeconds);
        if (!turret.isLimelightSettled()) {
            lastUseful = nowSeconds; // still on its way to the target: keep going
        }
        if (turret.limelightTargetOutOfReach()) {
            return Status.OUT_OF_REACH;
        }
        return locked ? Status.LOCKED : Status.TURNING;
    }

    /** Turn angle to the red hive from the last frame, degrees right positive; NaN if none. */
    public double getLastTurnDegrees() {
        return lastTurnDegrees;
    }

    /** Call when the driver lets go, so the next press starts fresh. */
    public void reset() {
        turret.clearLimelightTarget();
        lastUseful = Double.NEGATIVE_INFINITY;
        lastTurnDegrees = Double.NaN;
    }
}
