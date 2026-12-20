package org.firstinspires.ftc.teamcode.robot.avoidance;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Settings for avoiding other robots. Values marked TUNE are first guesses: check them with
 * "Robot Avoidance Test" before a match. All distances are inches, angles degrees.
 */
@Configurable
public class AvoidanceConfig {
    // ---- Our robot and theirs, as circles around each centre ----
    /** Our robot. Matches the radius the teleop gives the Bass planner. */
    public static double OUR_RADIUS_IN = 11.5;
    /** Another robot, centre to bumper. 18 in square robots are 9 to 12.7 in. TUNE */
    public static double OTHER_RADIUS_IN = 10.0;

    // ---- Teleop assist ----
    /** Gap between the two robots where the assist starts slowing motion toward the other robot. TUNE */
    public static double SLOW_START_GAP_IN = 16.0;
    /** Gap at which motion toward the other robot is fully stopped. TUNE */
    public static double STOP_GAP_IN = 2.0;
    /**
     * How much of the blocked push is turned into sliding sideways around the other robot,
     * in the direction the driver is already leaning. 0 = only slow down.
     */
    public static double SLIDE_GAIN = 0.6;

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
