package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;

/** Settings for finding balls with the front webcam. Distances in inches, angles in degrees. */
@Configurable
public class BallVisionConfig {

    public static final String MODEL_FOLDER = "ball_model"; // in TeamCode/src/main/assets
    public static final String POLLEN_LABEL = "Pollen";
    public static double MIN_CONFIDENCE = 0.45; // best threshold listed on the model card

    // MEASURE height, forward and left with a ruler once the webcam is mounted, from the robot's centre
    // (midpoint of the 4 wheels). Then let "Ball Vision Test" work out the pitch and yaw: press X there.
    // Suggested mount from the CAD: 7 up, 10 forward, 0 left, tilted 20 degrees down. Higher is more
    // accurate far away but sees less right in front of the intake. Above 10 in, stay at least 8 in
    // ahead of the centre, or the turret hits it. Ball positions stay off until all of these are set.
    public static double CAMERA_HEIGHT = Double.NaN;   // lens above the floor
    public static double CAMERA_FORWARD = Double.NaN;  // toward the intake
    public static double CAMERA_LEFT = Double.NaN;
    public static double CAMERA_PITCH_UP = Double.NaN; // 0 = level, negative = tilted down
    public static double CAMERA_YAW_LEFT = 0;          // 0 = pointing straight ahead

    // Where the ball is put before pressing X in "Ball Vision Test", from the robot's centre
    public static double CALIBRATION_BALL_FORWARD = 30;
    public static double CALIBRATION_BALL_LEFT = 0;
    // "Ball Vision Test" compares where it sees a ball with this tape-measured spot. Try 24 to 48 in ahead.
    public static double CHECK_BALL_FORWARD = 36;
    public static double CHECK_BALL_LEFT = 0;
    // With no working camera when the auto starts, the vision autos run the same routine as "Full Auto"
    public static boolean BASELINE_WITHOUT_CAMERA = true;

    public static final double POLLEN_RADIUS = 1.4; // manual: 2.8 in diameter

    // Camera picture. Tune at each venue with "Ball Vision Test", then copy the numbers here.
    public static boolean LOCK_CAMERA = true;
    public static int EXPOSURE_MS = 15;
    public static int GAIN = 100;
    public static int WHITE_BALANCE = 4600; // kelvin

    // Searching
    public static double LOOK_SECONDS = 0.6;     // in each direction, longer if the model is slow
    public static double MAX_LOOK_SECONDS = 1.5;
    public static double MAX_SETTLE_SECONDS = 0.8; // longest to wait for the robot to stop turning before a look
    public static double LOOK_SWEEP_DEGREES = 35; // the second look is this far left, away from the centre line
    public static double MAX_TURN_RATE = 1.5; // rad/s, pictures blur when turning faster
    public static double MAX_RANGE = 72;
    // A ball is dropped if its size says it's this many times nearer or farther than its place in the
    // picture says. That catches balls held up off the floor and things that aren't balls. 1 or less = off.
    public static double SIZE_CHECK = 1.8;
    // Part of the picture's top to leave out, 0 to 0.5, so the rest gets more of the model's pixels.
    // Off, because it changes what balls look like to the model: try score_model.py --crop-top first.
    public static double CROP_TOP = 0;
    public static boolean LOOK_WHILE_DRIVING = true; // turn off if the model slows the drive loop

    // Remembering balls
    public static double SAME_BALL_RADIUS = 5;
    public static int PICTURES_TO_CONFIRM = 3;
    public static int PICTURES_TO_DROP = 4; // looked at the spot and it wasn't there
    public static double REMEMBER_SECONDS = 12;

    // Field limits. G402: in auto, leave balls on the other alliance's side alone.
    public static final double FIELD_SIZE = 141.5;
    public static double CENTER_LINE_MARGIN = 12;
    public static double WALL_MARGIN = 2;

    // Collecting. From the CAD: robot centre to the intake roller axle is 7.6 in.
    public static final int CAPACITY = 4;
    public static double INTAKE_REACH = 7.6;
    public static double RETARGET_DISTANCE = 2;  // how far a ball has to move before the path changes
    public static double RETARGET_SECONDS = 0.3; // shortest time between path changes
    public static double PICKUP_WAIT_SECONDS = 0.5;
    public static double RETRY_PUSH = 4;         // how much farther to drive on the second try
    public static double RETRY_SECONDS = 1.0;
    public static double BACK_UP = 12;           // after a miss, to see what's right in front again
    public static double BACK_UP_SECONDS = 0.4;

    // Time plan. These are guesses: time a few real drives and correct them.
    public static double DRIVE_SPEED = 30;       // in/s, average including speeding up and slowing down
    public static double SECONDS_PER_BALL = 0.7;
    public static double SHOOT_SECONDS = 4;
    public static double SPARE_SECONDS = 2;
    public static double MIN_TRIP_SECONDS = 3;
    // Go to the garden before chasing seen balls, until it stops giving any. In the simulator this scored
    // about 1.5 more with a full garden and about 0.7 fewer with an empty one.
    public static boolean GARDEN_FIRST = true;
    public static double GARDEN_DRY_SECONDS = 1; // this long at the garden with no ball coming in means it's dry
    // After the garden, collect from the park flower, then the garden flower, before chasing balls by sight.
    // In the simulator a real match start scored 12 with this on and 8 with it off.
    public static boolean USE_FLOWERS = true;
    public static double FLOWER_SECONDS = 3;     // a flower is only visited with this long to spend at it
    // The garden and each flower start a match with this many balls, so after taking that many the
    // robot doesn't go back to it. 0: keep going back until one comes up dry.
    public static int SOURCE_BALLS = 4;
    public static boolean TOP_UP_ON_LAST_TRIP = true; // on the last trip, fill a part load at the garden
    // Take a ball beside the hive wall from another side. Off: in the simulator it scored more only when
    // the garden ran short, and the robot touched the hive wall in about 6 autos out of 10.
    public static boolean TRY_OTHER_SIDES = false;
    public static boolean PLAN_AROUND_OBSTACLES = true; // ask the path planner how far each ball really is

    // Teleop assist on gamepad 1: hold the right bumper to turn toward a ball,
    // or the right trigger to drive to it with the intake on
    public static boolean TELEOP_ASSIST = true;
    public static double ASSIST_POWER_PER_DEGREE = 0.015;
    public static double ASSIST_MAX_POWER = 0.4;
    public static double ASSIST_WIDEST_BEARING = 50;

    // Run logs, saved on the Control Hub
    public static boolean SAVE_LOGS = true;
    public static int MAX_PHOTOS_PER_RUN = 12;

    public static boolean cameraMeasured() {
        return Double.isFinite(CAMERA_HEIGHT) && Double.isFinite(CAMERA_PITCH_UP)
                && Double.isFinite(CAMERA_FORWARD) && Double.isFinite(CAMERA_LEFT)
                && Double.isFinite(CAMERA_YAW_LEFT);
    }

    /** True if a ball here is on the field and safely on our side of the centre line. */
    public static boolean isOurs(double x, double y, RobotConfig.AllianceColor alliance) {
        double centerLine = FIELD_SIZE / 2.0;
        boolean onField = x > WALL_MARGIN && x < FIELD_SIZE - WALL_MARGIN
                && y > WALL_MARGIN && y < FIELD_SIZE - WALL_MARGIN;
        boolean ourSide = alliance == RobotConfig.AllianceColor.RED
                ? x < centerLine - CENTER_LINE_MARGIN
                : x > centerLine + CENTER_LINE_MARGIN;
        return onField && ourSide;
    }
}
