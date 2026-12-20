package org.firstinspires.ftc.teamcode.robot.avoidance;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Settings for avoiding other robots. Values marked TUNE are first guesses: check them with
 * "Robot Avoidance Test" before a match. All distances are inches, angles degrees.
 */
@Configurable
public class AvoidanceConfig {
    // ---- Our robot (a rectangle that turns with us) and theirs (a circle) ----
    /**
     * Half our length, front to back, and half our width. From the CAD (Main Copy 1): the frame is
     * 16.7 x 18.4 in. Both are set to the longer side so it is right whichever way is forward. TUNE:
     * set the real front-to-back and side-to-side halves once checked on the robot.
     */
    public static double OUR_HALF_LENGTH_IN = 9.2;
    public static double OUR_HALF_WIDTH_IN = 9.2;
    /** Our corner, centre to corner. Used where a direction is not known. */
    public static double ourRadiusIn() {
        return Math.hypot(OUR_HALF_LENGTH_IN, OUR_HALF_WIDTH_IN);
    }
    /**
     * Centre to our edge along a direction given in our own frame (0 = straight ahead, left
     * positive): the rectangle's size seen that way.
     */
    public static double ourExtentIn(double robotFrameAngleRad) {
        double c = Math.abs(Math.cos(robotFrameAngleRad));
        double s = Math.abs(Math.sin(robotFrameAngleRad));
        double alongLength = c < 1e-9 ? Double.POSITIVE_INFINITY : OUR_HALF_LENGTH_IN / c;
        double alongWidth = s < 1e-9 ? Double.POSITIVE_INFINITY : OUR_HALF_WIDTH_IN / s;
        return Math.min(alongLength, alongWidth);
    }
    /** Another robot, centre to bumper. 18 in square robots are 9 to 12.7 in. TUNE */
    public static double OTHER_RADIUS_IN = 10.0;

    // ---- Balls (seen by the same webcam, for the driving network) ----
    /** POLLEN diameter (yellow), from the manual. */
    public static double POLLEN_DIAMETER_IN = 2.8;
    /** NECTAR diameter (red or blue), from the manual. */
    public static double NECTAR_DIAMETER_IN = 3.6;
    /** A ball is a blob at least this round (1 = perfect circle). TUNE */
    public static double BALL_MIN_CIRCULARITY = 0.6;
    /** ...no more stretched than this... */
    public static double BALL_MAX_ASPECT = 1.6;
    /** ...and at least this many pixels. TUNE */
    public static double BALL_MIN_AREA_PX = 60;

    // ---- Camera ----
    /**
     * Use the webcam to see other robots (dodging and planning around them). Set before init.
     * Crash detection does not need it and has its own switch below.
     */
    public static boolean CAMERA_AVOIDANCE_ON = true;

    // ---- Dodging: get out of a robot's way, then carry on ----
    /** Dodge when the gap to another robot is below this, whatever it is doing. TUNE */
    public static double DODGE_GAP_IN = 6.0;
    /** Dodge when a robot comes at us faster than this (in/s)... TUNE */
    public static double DODGE_CLOSING_SPEED_IN_S = 8.0;
    /** ...and would reach us within this many seconds. TUNE */
    public static double DODGE_TIME_TO_CONTACT_S = 1.2;
    /** How far one dodge moves the robot. */
    public static double DODGE_STEP_IN = 20.0;
    /** Extra room wanted between the bodies at the dodge spot. */
    public static double DODGE_CLEARANCE_IN = 4.0;
    /** Other robots' positions are looked at this far ahead when picking the dodge spot. */
    public static double DODGE_LOOKAHEAD_S = 0.5;
    /** A dodge ends when the robot is this close to the dodge spot... */
    public static double DODGE_REACHED_IN = 3.0;
    /** ...or after this long, whichever is first. Then it carries on with what it was doing. */
    public static double DODGE_TIMEOUT_S = 1.5;
    /** Most dodges in a row before carrying on anyway, so it cannot be herded forever. */
    public static int MAX_DODGES_IN_A_ROW = 3;
    /** Auto: a drive may run this much longer than its time limit to make up for dodging. */
    public static double AUTO_DODGE_EXTRA_TIME_S = 2.5;

    // ---- Tracking what the camera sees ----
    /** Two sightings closer than this are the same robot. */
    public static double MATCH_RADIUS_IN = 14.0;
    /** Sightings needed before a robot is avoided, so one bad frame is ignored. */
    public static int CONFIRM_SIGHTINGS = 2;
    /** A robot not seen for this long is forgotten: robots move, a stale spot is worse than none. */
    public static double FORGET_AFTER_S = 0.75;
    /** Weight of a new sighting in the smoothed position (0..1). */
    public static double POSITION_SMOOTHING = 0.5;
    /** Weight of a new measurement in the smoothed velocity (0..1). */
    public static double VELOCITY_SMOOTHING = 0.4;
    /** Sightings this close to a field wall or a field structure are not robots. */
    public static double FIELD_EDGE_MARGIN_IN = 3.0;
    public static double FIELD_SIZE_IN = 141.5;

    // ---- Crash detection (odometry only, works without the camera) ----
    /** Turn crash detection on or off. */
    public static boolean CRASH_DETECTION_ON = true;
    /** Slower than this (in/s) while driving counts as not moving. TUNE */
    public static double STALL_SPEED_IN_S = 2.0;
    /** ...unless turning faster than this (deg/s): a turn in place is not a stall. */
    public static double STALL_TURN_DEG_S = 20.0;
    /** Not moving for this long while driving is a stall. TUNE */
    public static double STALL_TIME_S = 0.6;
    /** A bump needs at least this speed (in/s) first... TUNE */
    public static double BUMP_MIN_SPEED_IN_S = 15.0;
    /** ...and then losing this share of it... */
    public static double BUMP_DROP_FRACTION = 0.6;
    /** ...within this long. Pedro braking is slower than this. TUNE */
    public static double BUMP_WINDOW_S = 0.12;
    /** Speed smoothing for crash detection: 0 = raw, near 1 = very smooth. */
    public static double CRASH_SPEED_SMOOTHING = 0.3;
    /** Closer than this to the goal, Pedro slows down on purpose: no crash checks. */
    public static double CRASH_IGNORE_NEAR_GOAL_IN = 10.0;
    /** After a crash, back up this far, away from what we hit. */
    public static double CRASH_BACKOFF_IN = 8.0;
    /** The planner keeps away from where we hit something for this long. */
    public static double CRASH_REMEMBER_S = 4.0;
    /** No new crash is reported this soon after one. */
    public static double CRASH_COOLDOWN_S = 1.0;

    // ---- Where a moving robot is going ----
    /** A robot slower than this is treated as standing still. */
    public static double MOVING_SPEED_IN_S = 4.0;
    /** A moving robot is also kept out of where it will be over this many seconds... */
    public static double PREDICT_HORIZON_S = 1.5;
    /** ...checked at this spacing. */
    public static double PREDICT_STEP_S = 0.5;

    // ---- Path following in teleop (auto park, best shoot spot) ----
    /** A planned path that passes closer than this to a robot's centre is blocked and re-planned. */
    public static double PATH_BLOCKED_IN = 20.0;
    /** Bass is slow: re-plan at most this often. */
    public static double REPLAN_MIN_INTERVAL_S = 0.5;

    // ---- Camera (webcam named "logitech") ----
    /** Camera centre ahead of the robot centre. TUNE: measure it. */
    public static double CAMERA_FORWARD_IN = 10.0;
    /** Camera centre left of the robot centre. TUNE: measure it. */
    public static double CAMERA_LEFT_IN = 0.0;
    /** Camera yaw from straight ahead, left positive. TUNE */
    public static double CAMERA_YAW_DEG = 0.0;
    public static int IMAGE_WIDTH_PX = 640;
    public static int IMAGE_HEIGHT_PX = 480;
    /** Horizontal field of view at 640x480. Logitech C270 is about 55, C920 about 70. TUNE */
    public static double CAMERA_HFOV_DEG = 55.0;

    // ---- What counts as a robot sign (R401: alliance colour, at least 6.5 in wide, 2.5 in tall) ----
    /**
     * Width a sign is assumed to have. The rule's minimum: a bigger sign then reads closer
     * than it is, which errs on the safe side.
     */
    public static double SIGN_WIDTH_IN = 6.5;
    /** Long side over short side of the fitted box. A ball is about 1. Signs are 2.6 or more. TUNE */
    public static double SIGN_MIN_ASPECT = 1.6;
    /** Floor tape is a long thin strip: refuse anything longer than this. TUNE */
    public static double SIGN_MAX_ASPECT = 6.0;
    /** Balls are round (circularity near 1). Signs are rectangles (about 0.6 to 0.75). TUNE */
    public static double SIGN_MAX_CIRCULARITY = 0.8;
    /** Share of the fitted box the colour fills. Rectangles fill most of it. TUNE */
    public static double SIGN_MIN_DENSITY = 0.6;
    /** Smallest blob looked at, in pixels of area. Smaller is too far or noise. TUNE */
    public static int SIGN_MIN_AREA_PX = 150;
    /** Robots farther than this are ignored: too far to matter and too far to place well. */
    public static double MAX_RANGE_IN = 96.0;
}
