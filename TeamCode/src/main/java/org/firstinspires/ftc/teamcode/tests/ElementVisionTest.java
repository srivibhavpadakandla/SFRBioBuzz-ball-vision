package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.FieldObstacles;

import bass.BassPlanner;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

import java.util.ArrayList;
import java.util.List;

/**
 * Shows the nearest ball's angle and distance, from init on. After start, hold A: the robot turns on the
 * spot until the camera sees a ball, then Pedro drives to it. Once the ball has gone into the
 * intake it turns again to find the next. Only pollen is picked (our robot can't take in nectar), and a
 * pollen ball with nectar in the way is skipped. Let go of A, or move
 * a stick, to take over. Everything is slow on purpose.
 * The intake runs while Pedro drives to a ball and while a ball is close, then stays on for a moment,
 * because a ball about to be picked up is under the camera and out of its view. The flower ramp stays up.
 * Driving to a ball follows a route from Bass around the hives, flowers, walls and any nectar in view, so
 * the robot must start where the teleop starts (or carry its position over from an auto).
 * Nothing on the robot can see another robot. If the robot is meant to be driving or turning and is not
 * moving, something is in the way, so it stops and waits for A to be let go.
 * Needs the drive motors, the Pinpoint, the "logitech" webcam, the intake and trigger motors and the
 * flower ramp servos. The team's hardware setup also asks for the pollen gate servo, though nothing here moves it.
 */
@TeleOp(name = "Element Vision Test", group = "Tests")
public class ElementVisionTest extends OpMode {
    // Where things are on the robot, in inches ahead of its centre. The intake is from the CAD. The camera
    // is the mount the CAD suggests; measure the real one. Both are taken to be on the centre line.
    static final double CAMERA_FORWARD_INCHES = 10;
    static final double INTAKE_FORWARD_INCHES = 7.6;
    static final double DRIVE_PAST_INCHES = 4; // the intake roller goes this far past the ball

    // Pedro's top speed here; flat out is about 72. Pedro's power is in proportion to this, and in the team's
    // simulator (FTCodeSim, with these Pedro numbers) a limit of 10 was too little power to get the robot
    // rolling at all.
    static final double BALL_SPEED_INCHES_PER_SECOND = 24; // was 16
    private static final double STICK_SCALE = 0.35; // full stick gives this much power
    private static final double SEARCH_TURN_POWER = 0.35; // turning on the spot to look for a ball (was 0.25)
    private static final double STEADY_SECONDS = 0.4; // stand still with the ball in view this long before driving
    private static final double FLICKER_SECONDS = 0.3; // a ball missing for less than this is still there
    static final double PICKUP_INCHES = 18; // a ball this close to the camera is about to go under it
    static final double INTAKE_KEEP_ON_SECONDS = 2; // how long the intake stays on after its last reason to run
    static final double MOVING_INCHES_PER_SECOND = 2; // slower than this counts as standing still
    static final double BLOCKED_SECONDS = 1; // standing still this long while Pedro drives means blocked
    private static final double NEARLY_THERE_INCHES = 4; // slowing down at the end of the path is not blocked
    private static final double TURNING_DEGREES = 3; // a search that turns less than this in that time is blocked
    static final String BLOCKED = "BLOCKED: the robot is not moving (let go of A)";
    // Bumped into something (a hive, a wall, a robot): back away and look again, up to MAX_BACK_OFFS times.
    static final double BACK_OFF_SECONDS = 0.7;
    static final double BACK_OFF_POWER = 0.3;
    static final int MAX_BACK_OFFS = 3;
    static final String BACKING_OFF = "bumped into something: backing away";

    protected final PoseFactory poseFactory = PoseFactory.degrees();
    protected final RobotHardware robot = new RobotHardware();
    private final ElapsedTime clock = new ElapsedTime();
    protected Drivetrain drivetrain;
    private ElementVision vision;
    private Intake intake;
    // Pedro's own limit, put back in stop(). Kept for the life of the app, so that a run that ends badly
    // can never get the slow limit saved as the usual one.
    private static Double usualMaxVelocity;
    private double intakeOffSeconds = 0;
    private double ballSeenSinceSeconds = Double.NaN;
    private double ballLastSeenSeconds = Double.NEGATIVE_INFINITY;
    private double searchHeadingRadians = Double.NaN; // the heading at the last loop of this search
    private double searchTurnedDegrees = 0;
    private double searchCheckpointDegrees = 0; // how far the search had turned when it last got somewhere
    private double lastMovingSeconds = 0;
    private boolean blocked = false; // until A is let go
    private String route = "none yet";
    private double blockedSinceSeconds = Double.NaN;
    private int backOffs = 0; // in a row, without a drive that got where it was going
    private boolean wasDriving = false;
    private String driveReason = "driving to the ball";

    @Override
    public void init() {
        robot.initLogitech(hardwareMap);
        robot.initIntakeTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap); // Pedro is the only thing that powers the drive motors
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        vision = openVision();
        vision.beginAutoFind(); // on from init, so Camera Stream on the Driver Station shows the boxes
    }

    @Override
    public void init_loop() {
        vision.update();
        showBall();
    }

    @Override
    public void start() {
        // The limit lives in the team's shared Pedro settings, so stop() puts the old value back.
        if (usualMaxVelocity == null) {
            usualMaxVelocity = Constants.foresightConfig.maxVelocityConstraint.get();
        }
        Constants.foresightConfig.maxVelocityConstraint.set(BALL_SPEED_INCHES_PER_SECOND);
        Drivetrain.follower.setPose(startPose());
        intake.retractRamp(); // the flower ramp stays out of the way of the balls
    }

    @Override
    public void loop() {
        Follower follower = Drivetrain.follower;
        vision.update();
        follower.update();
        afterFollowerUpdate(follower);
        double now = clock.seconds();
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);
        boolean driverIsDriving = axial != 0.0 || lateral != 0.0 || yaw != 0.0;

        stopIfTakenOverOrBlocked(follower, driverIsDriving, now);
        if (wasDriving && !follower.isBusy() && !blocked) {
            backOffs = 0; // that drive got where it was going
        }
        wasDriving = follower.isBusy();
        String doing = driveReason;
        Pose goal = destination(follower.pose());
        if (driverIsDriving || !gamepad1.a) {
            resetSearch();
            blocked = false;
            backOffs = 0;
            blockedSinceSeconds = Double.NaN;
            drivetrain.simpleDrive(axial * STICK_SCALE, lateral * STICK_SCALE, yaw * STICK_SCALE);
            doing = driverIsDriving ? "driver" : "waiting (hold A to find a ball)";
        } else if (blocked) {
            doing = backAway(follower, now);
        } else if (!follower.isBusy() && goal != null && !isAt(follower.pose(), goal)) {
            resetSearch();
            lastMovingSeconds = now;
            driveReason = "driving to the shooting spot";
            follower.follow(routeTo(follower.pose(), goal));
            doing = driveReason;
        } else if (!follower.isBusy() && standStillReason() != null) {
            resetSearch();
            follower.manual(0, 0, 0);
            doing = standStillReason();
        } else if (!follower.isBusy()) {
            doing = lookForBall(follower, now);
        }
        boolean intakeOn = runIntake(follower.isBusy(), now);

        showBall();
        telemetry.addData("doing", doing);
        telemetry.addData("intake", intakeOn ? "on" : "off");
        telemetry.addData("route", route);
        Pose pose = follower.pose();
        telemetry.addData("robot (x, y, heading)", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void stop() {
        if (usualMaxVelocity != null) {
            Constants.foresightConfig.maxVelocityConstraint.set(usualMaxVelocity);
        }
        if (intake != null) {
            intake.setIntakePower(0.0);
        }
        if (vision != null) {
            vision.close();
        }
    }

    /** Opens the camera and the ball model. Apart, so the driving can be run in the simulator without them. */
    protected ElementVision openVision() {
        return new ElementVision(robot.logitech);
    }

    /**
     * Where the robot is when start is pressed: where the auto left it, or the teleop's start spot. Bass
     * routes around the hives from this, so the robot must really start there.
     */
    protected Pose startPose() {
        DataStorage stored = new DataStorage();
        return stored.hasPose() ? stored.getPoseStoragePose() : poseFactory.of(132.75, 133, 0);
    }

    /** Runs every loop, straight after Pedro has worked out where the robot is. */
    protected void afterFollowerUpdate(Follower follower) {
    }

    /** Somewhere to drive to instead of looking for a ball (as the shooting spot), or null. */
    protected Pose destination(Pose here) {
        return null;
    }

    /** True once the current search has turned all the way round without seeing a ball. */
    protected boolean searchedAllRound() {
        return searchTurnedDegrees >= 360;
    }

    /** Within 4 inches and 10 degrees. */
    static boolean isAt(Pose here, Pose goal) {
        return Math.hypot(here.x() - goal.x(), here.y() - goal.y()) < 4
                && Math.abs(headingChangeDegrees(here.heading(), goal.heading())) < 10;
    }

    /** Blocked: reverse for a moment and look again; after MAX_BACK_OFFS in a row, stop until A is let go. */
    private String backAway(Follower follower, double now) {
        if (backOffs >= MAX_BACK_OFFS) {
            follower.manual(0, 0, 0);
            return BLOCKED;
        }
        if (Double.isNaN(blockedSinceSeconds)) {
            blockedSinceSeconds = now;
        }
        if (now - blockedSinceSeconds < BACK_OFF_SECONDS) {
            follower.manual(-BACK_OFF_POWER, 0, 0);
            return BACKING_OFF;
        }
        follower.manual(0, 0, 0);
        backOffs++;
        blocked = false;
        blockedSinceSeconds = Double.NaN;
        resetSearch();
        lastMovingSeconds = now;
        return "backed away, looking again";
    }

    /** Something to stand still for instead of looking for a ball, shown on the Driver Station; or null. */
    protected String standStillReason() {
        return null;
    }

    /** True while balls are being fed to the launcher, which needs the intake running. */
    protected boolean isFeeding() {
        return false;
    }

    /** Ends Pedro's drive when the driver takes over, or when the robot is being held still by something. */
    private void stopIfTakenOverOrBlocked(Follower follower, boolean driverIsDriving, double now) {
        if (!follower.isBusy()) {
            return;
        }
        boolean nearlyThere = follower.remainingDistance() < NEARLY_THERE_INCHES;
        lastMovingSeconds = lastMovingSeconds(lastMovingSeconds, now, follower.velocity().linSpeed(), nearlyThere);
        if (isBlocked(lastMovingSeconds, now)) {
            blocked = true;
        }
        if (blocked || !gamepad1.a || driverIsDriving) {
            follower.stop();
        }
    }

    /** A is held and Pedro is not driving: go to a ball in view, or turn on the spot to find one. */
    private String lookForBall(Follower follower, double now) {
        Pose here = follower.pose();
        if (vision.elementDetected()) {
            ballLastSeenSeconds = now;
            if (Double.isNaN(ballSeenSinceSeconds)) {
                ballSeenSinceSeconds = now;
            }
        }
        if (now - ballLastSeenSeconds < FLICKER_SECONDS) {
            // Stand still first, so the angle and distance are measured from where the robot really is.
            follower.manual(0, 0, 0);
            lastMovingSeconds = now; // standing still on purpose is not being blocked
            if (!vision.elementDetected() || now - ballSeenSinceSeconds < STEADY_SECONDS) {
                return "ball in view, steadying";
            }
            Pose spot = pickupPose(here);
            resetSearch();
            lastMovingSeconds = now; // give it time to get going before calling it blocked
            driveReason = "driving to the ball";
            follower.follow(routeTo(here, spot));
            return "driving to the ball";
        }
        ballSeenSinceSeconds = Double.NaN;
        return turnToSearch(follower, here.heading(), now);
    }

    /** Keeps turning on the spot until a ball is seen. Stops if the robot is not turning, as when it is against a wall. */
    private String turnToSearch(Follower follower, double headingRadians, double now) {
        if (Double.isNaN(searchHeadingRadians)) {
            lastMovingSeconds = now; // the search starts here
        } else {
            searchTurnedDegrees += Math.abs(headingChangeDegrees(searchHeadingRadians, headingRadians));
        }
        searchHeadingRadians = headingRadians;
        if (searchTurnedDegrees - searchCheckpointDegrees >= TURNING_DEGREES) {
            searchCheckpointDegrees = searchTurnedDegrees;
            lastMovingSeconds = now;
        }
        if (isBlocked(lastMovingSeconds, now)) {
            blocked = true; // backAway takes over next loop
            follower.manual(0, 0, 0);
            return BACKING_OFF;
        }
        follower.manual(0, 0, SEARCH_TURN_POWER);
        return "turning to look for a ball";
    }

    /**
     * The way to the pickup spot, worked out by Bass around the hives, flowers and walls and any nectar the
     * camera can see. If Bass finds no way, a straight line (the nectar check has already made sure no
     * nectar is on it).
     */
    private Path routeTo(Pose here, Pose spot) {
        List<double[]> nectar = new ArrayList<>();
        for (double[] n : vision.getNectarSeen()) {
            nectar.add(ballOnField(here.x(), here.y(), here.heading(), n[0], n[1]));
        }
        try {
            BassPlanner planner = FieldObstacles.planner(nectar);
            Path planned = drivetrain.bassToPath(here, spot, planner);
            // A ball close to a hive or wall puts the pickup spot inside Bass's keep-out zone; then its route
            // stops short or starts elsewhere, so only a route from here all the way to the spot is used.
            if (planned != null && FieldObstacles.routeJoins(planner.getResultList(), here.x(), here.y(), spot.x(), spot.y())) {
                route = "Bass, around the field and " + nectar.size() + " nectar";
                return planned.linear(here, spot);
            }
            route = "straight (no Bass route all the way to the ball)";
        } catch (RuntimeException e) {
            route = "straight (Bass failed: " + e.getMessage() + ")";
        }
        return Paths.line(here, spot).linear(here, spot);
    }

    private void resetSearch() {
        ballSeenSinceSeconds = Double.NaN;
        ballLastSeenSeconds = Double.NEGATIVE_INFINITY;
        searchHeadingRadians = Double.NaN;
        searchTurnedDegrees = 0;
        searchCheckpointDegrees = 0;
    }

    /** Returns whether the intake is on. */
    private boolean runIntake(boolean drivingToBall, double now) {
        boolean ballIsClose = isCloseEnoughToPickUp(vision.elementDetected(), vision.getElementDistanceInches());
        intakeOffSeconds = intakeOffSeconds(intakeOffSeconds, now, drivingToBall || ballIsClose);
        boolean intakeOn = now < intakeOffSeconds;
        intake.updateIntake(isFeeding(), intakeOn, false);
        return intakeOn;
    }

    private void showBall() {
        telemetry.addData("ball", vision.elementDetected() ? vision.getElementColor() : "none");
        telemetry.addData("tx (deg, + is right)", vision.getElementDeltaX());
        telemetry.addData("distance (in)", vision.getElementDistanceInches());
        telemetry.addData("nectar seen (steering clear)", vision.getNectarCount());
    }

    /** Where the robot's centre should end up so that the intake has gone over the ball. */
    private Pose pickupPose(Pose here) {
        double[] spot = pickupSpot(here.x(), here.y(), here.heading(), vision.getElementDeltaX(),
                vision.getElementDistanceInches());
        return poseFactory.of(spot[0], spot[1], Math.toDegrees(spot[2]));
    }

    /**
     * {x, y, heading} for the robot's centre that puts the intake DRIVE_PAST_INCHES beyond the ball, driving
     * straight at it. The camera gives the angle and distance from itself, not from the robot's centre, and
     * the distance is how far ahead of the camera the ball is, not how far away along that angle.
     */
    static double[] pickupSpot(double x, double y, double headingRadians, double txDegrees, double aheadOfCameraInches) {
        double[] ball = ballOnField(x, y, headingRadians, txDegrees, aheadOfCameraInches);
        double ballX = ball[0];
        double ballY = ball[1];
        double direction = Math.atan2(ballY - y, ballX - x);
        double travel = Math.max(0, Math.hypot(ballX - x, ballY - y) - INTAKE_FORWARD_INCHES + DRIVE_PAST_INCHES);
        return new double[] {x + travel * Math.cos(direction), y + travel * Math.sin(direction), direction};
    }

    /** {x, y} on the field of a ball the camera sees txDegrees to the right, aheadOfCameraInches ahead of it. */
    static double[] ballOnField(double x, double y, double headingRadians, double txDegrees, double aheadOfCameraInches) {
        double ahead = CAMERA_FORWARD_INCHES + aheadOfCameraInches;
        double toTheRight = aheadOfCameraInches * Math.tan(Math.toRadians(txDegrees));
        double cos = Math.cos(headingRadians);
        double sin = Math.sin(headingRadians);
        return new double[] {x + ahead * cos + toTheRight * sin, y + ahead * sin - toTheRight * cos};
    }

    /** How far the robot turned between two headings, in degrees from -180 to 180, the short way round. */
    static double headingChangeDegrees(double fromRadians, double toRadians) {
        double degrees = Math.toDegrees(toRadians - fromRadians) % 360;
        if (degrees > 180) {
            return degrees - 360;
        }
        return degrees <= -180 ? degrees + 360 : degrees;
    }

    /** True when the camera sees a ball near enough that it is about to go under the camera. */
    static boolean isCloseEnoughToPickUp(boolean ballDetected, double distanceInches) {
        return ballDetected && distanceInches <= PICKUP_INCHES;
    }

    /** When the intake should switch off: a moment after the last time there was a reason to run it. */
    static double intakeOffSeconds(double currentOffSeconds, double nowSeconds, boolean hasReasonToRun) {
        return hasReasonToRun ? nowSeconds + INTAKE_KEEP_ON_SECONDS : currentOffSeconds;
    }

    /** The last time the robot was moving, or was close enough to the end of its path to be slowing down. */
    static double lastMovingSeconds(double previousSeconds, double nowSeconds, double inchesPerSecond, boolean nearlyThere) {
        return inchesPerSecond >= MOVING_INCHES_PER_SECOND || nearlyThere ? nowSeconds : previousSeconds;
    }

    /** True when Pedro has been driving for a while and the robot has not moved. */
    static boolean isBlocked(double lastMovingSeconds, double nowSeconds) {
        return nowSeconds - lastMovingSeconds > BLOCKED_SECONDS;
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}
