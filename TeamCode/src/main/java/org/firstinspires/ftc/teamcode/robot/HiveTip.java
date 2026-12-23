package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/**
 * Which side of our HIVE is up: the one to shoot from and at. The tags are on the bottom of its two cells. On the
 * raised cell they lean out, to where the robot shoots from; on the lowered one they lean in. So from the shooting
 * spot on the raised side the Limelight sees tags, and from the other one it sees none at all. Nearer to the hive it
 * can see either, and it tells them apart by how high they are. (Going by which look bigger, as HiveVision does, is
 * wrong under the hive: there the lowered ones are nearer to the camera.)
 * Names as in the team's code: the garden side is the audience's for red and the far one for blue.
 */
public class HiveTip {
    static final int SAME_READS_TO_TRUST = 3; // pictures in a row
    static final double NO_TAGS_SECONDS = 0.5; // looking at the hive this long without a tag means there are none
    static final double SEEN_SECONDS = 0.2; // how long a picture counts: a ball can hide the tags for one or two
    static final int BLIND_AFTER = 3; // times in a row
    // Inches, from the CAD of the field and of our robot.
    private static final double RAISED_TAGS_HEIGHT = 49.8;
    private static final double LOWERED_TAGS_HEIGHT = 35.5;
    private static final double RED_HIVE_X = 58;
    private static final double BLUE_HIVE_X = 83.5;
    private static final double HIVE_Y = 70.75;
    private static final double TAGS_FROM_MIDDLE = 12.4; // of the hive, along y: 13.1 on a raised cell, 11.6 on a lowered one
    private static final double[] TAGS_TO_THE_RIGHT = {-6.5, -2.75, 2.75, 6.5}; // by number, for who looks from that side
    private static final int FIRST_TAG = 30; // four on each cell, up to 45
    private static final double LIMELIGHT_HEIGHT = 15.1;
    private static final double LIMELIGHT_BEHIND_TURRET = 4.2;
    private static final double TURRET_AHEAD = 2; // of the robot's centre
    private static final double TOO_NEAR = 12; // here a small mistake in where the robot is changes the answer
    private static final double CLEARLY = 3; // from halfway between the two heights; the hive may be just tipping

    private final RobotConfig.AllianceColor alliance;
    private RobotConfig.TipState tip = null;
    private RobotConfig.TipState lastRead = null;
    private int sameReads = 0;
    private RobotConfig.TipState seenUp = null; // in the last picture with our tags in it, however little it tells
    private double seenSeconds = Double.NaN;
    private double tagHeight = Double.NaN;
    private double noTagsSince = Double.NaN;
    private int timesNothingSeen = 0; // in a row, each from a shooting spot

    public HiveTip(RobotConfig.AllianceColor alliance) {
        this.alliance = alliance;
    }

    /** True for the side away from the audience. The field is turned round for blue, not mirrored. */
    public static boolean isFarSide(RobotConfig.TipState side, RobotConfig.AllianceColor alliance) {
        boolean isPark = side == RobotConfig.TipState.PARK || side == RobotConfig.TipState.PARK_IDK;
        return isPark == (alliance == RobotConfig.AllianceColor.RED);
    }

    /** Every new Limelight picture; there is where the robot was when it was taken. */
    public void read(List<LLResultTypes.FiducialResult> tags, Pose there, double nowSeconds) {
        RobotConfig.TipState seen = sideUp(tags, there, 0);
        if (seen == null) {
            return;
        }
        noTagsSince = Double.NaN;
        seenUp = seen;
        seenSeconds = nowSeconds;
        RobotConfig.TipState read = sideUp(tags, there, CLEARLY);
        if (read == null) {
            return;
        }
        sameReads = read == lastRead ? sameReads + 1 : 1;
        lastRead = read;
        if (sameReads >= SAME_READS_TO_TRUST) {
            tip = read;
            timesNothingSeen = 0;
        }
    }

    /**
     * Every loop. isInView: the Limelight looks at our hive from the shooting spot on that side, so it would see the
     * tags there if they were up. If there are none for a while, the other side must be up. But if there are none to
     * see from there either, nor from here once more, the Limelight has a problem, and going back and forth is no use.
     */
    public void look(RobotConfig.TipState from, boolean isInView, double nowSeconds) {
        if (!isInView || Double.isNaN(noTagsSince)) {
            noTagsSince = isInView ? nowSeconds : Double.NaN;
            return;
        }
        if (isBlind() || nowSeconds - noTagsSince < NO_TAGS_SECONDS) {
            return;
        }
        noTagsSince = Double.NaN;
        timesNothingSeen++;
        if (!isBlind()) {
            boolean isPark = from == RobotConfig.TipState.PARK || from == RobotConfig.TipState.PARK_IDK;
            tip = isPark ? RobotConfig.TipState.GARDEN_IDK : RobotConfig.TipState.PARK_IDK;
        }
    }

    /** PARK or GARDEN when seen, PARK_IDK or GARDEN_IDK when worked out from there being no tags; null until then. */
    public RobotConfig.TipState get() {
        return tip;
    }

    /** It has just seen that side up. Not any more once the hive is halfway through tipping. */
    public boolean isSeenUp(RobotConfig.TipState side, double nowSeconds) {
        return seenUp != null && isFarSide(seenUp, alliance) == isFarSide(side, alliance)
                && nowSeconds - seenSeconds < SEEN_SECONDS;
    }

    /** It sees no tags from either side: which side is up is a guess, and it's best to shoot anyway. */
    public boolean isBlind() {
        return timesNothingSeen >= BLIND_AFTER;
    }

    /** How high above the floor the last tag was, inches: about 50 on a raised cell, 35 on a lowered one. */
    public double getTagHeight() {
        return tagHeight;
    }

    /** From one picture, by the tags further than this from halfway between the two heights; null if there are none. */
    private RobotConfig.TipState sideUp(List<LLResultTypes.FiducialResult> tags, Pose there, double inches) {
        if (tags == null) {
            return null;
        }
        int parkIsUp = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag == null || !HiveAim.isOurHiveTag(tag.getFiducialId(), alliance)) {
                continue;
            }
            double height = height(tag, there);
            if (Double.isNaN(height)) {
                continue;
            }
            tagHeight = height;
            double aboveHalfway = height - (RAISED_TAGS_HEIGHT + LOWERED_TAGS_HEIGHT) / 2;
            if (Math.abs(aboveHalfway) > inches) {
                parkIsUp += isParkTag(tag.getFiducialId()) == aboveHalfway > 0 ? 1 : -1;
            }
        }
        if (parkIsUp == 0) {
            return null;
        }
        return parkIsUp > 0 ? RobotConfig.TipState.PARK : RobotConfig.TipState.GARDEN;
    }

    /** How high above the floor that tag is, inches; NaN if it is too near to say. */
    private double height(LLResultTypes.FiducialResult tag, Pose there) {
        double flip = HiveAim.imageFlipped ? -1 : 1;
        double pitch = Math.toRadians(Turret.llCameraPitchDegrees);
        double right = Math.tan(Math.toRadians(flip * tag.getTargetXDegrees()));
        double up = Math.tan(Math.toRadians(flip * tag.getTargetYDegrees()));
        double ahead = Math.cos(pitch) - up * Math.sin(pitch);
        double alongFloor = Math.hypot(right, ahead);
        double upPerInch = (Math.sin(pitch) + up * Math.cos(pitch)) / alongFloor;
        double away = away(tag.getFiducialId(), there, ahead / alongFloor, right / alongFloor);
        return away > TOO_NEAR ? LIMELIGHT_HEIGHT + away * upPerInch : Double.NaN;
    }

    /**
     * Inches along the floor from the Limelight to that tag. The Limelight is behind the turret's axle, whichever way
     * the turret points, so this also needs the direction in which it sees the tag, as an arrow 1 long: ahead and right.
     */
    private double away(int tag, Pose there, double ahead, double right) {
        // Who looks at the audience side sees the tags' numbers go up along x; the other side is turned round.
        double turned = isFarSide(isParkTag(tag) ? RobotConfig.TipState.PARK : RobotConfig.TipState.GARDEN, alliance) ? -1 : 1;
        double x = (alliance == RobotConfig.AllianceColor.RED ? RED_HIVE_X : BLUE_HIVE_X)
                + turned * TAGS_TO_THE_RIGHT[(tag - FIRST_TAG) % TAGS_TO_THE_RIGHT.length];
        double y = HIVE_Y - turned * TAGS_FROM_MIDDLE;
        double fromAxle = Math.hypot(x - there.x() - TURRET_AHEAD * Math.cos(there.heading()),
                y - there.y() - TURRET_AHEAD * Math.sin(there.heading()));
        double aside = LIMELIGHT_BEHIND_TURRET * right;
        return LIMELIGHT_BEHIND_TURRET * ahead + Math.sqrt(Math.max(0, fromAxle * fromAxle - aside * aside));
    }

    private boolean isParkTag(int id) {
        return HiveAim.isParkSideTag(id, alliance);
    }
}
