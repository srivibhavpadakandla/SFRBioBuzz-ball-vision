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
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PoseHistory;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

/**
 * Hold A: the robot goes from ball to ball. It remembers every ball the camera has seen (KnownBalls), and Pedro
 * drives it to the one it can have soonest. On the way it corrects its aim with each new picture, and changes to
 * another ball if that one turns out to be gone. When it knows of no ball it turns on the spot until the camera sees
 * one. Only pollen is picked (our robot can't take in nectar), and a pollen ball with nectar in the way is skipped:
 * it remembers nectar too.
 * Let go of A, or move a stick, to take over. Everything is slow on purpose. From init on, the Driver Station shows
 * the nearest ball's angle and distance.
 * The intake runs while Pedro drives and while a ball is close, then stays on for a moment, because a ball about to
 * be picked up is under the camera and out of its view. The flower ramp stays up.
 * It drives straight at a ball, because the intake is at the front. If it can't from where it is, as when the ball is
 * behind a hive's leg, it goes for another; if there is no other all the way round, it goes round to where it can.
 * With nothing at all to see it drives to another place and looks from there. Too close to a hive, flower or wall to
 * turn, it first moves to where there is room.
 * Those longer drives follow a route from Bass around the hives, flowers, walls and nectar, so
 * the robot must start where the teleop starts (or carry its position over from an auto).
 * Nothing on the robot can see another robot. If the robot is meant to be driving or turning and is not
 * moving, something is in the way, so it backs away and goes for another ball. It also leaves a ball that
 * is still there after it drove over it twice. After MAX_BACK_OFFS bumps in a row it stops until A is let go.
 * If the camera gives no pictures it stands still and says so.
 * Press Y any time to save a camera picture for training the ball model.
 * Needs the drive motors, the Pinpoint, the "logitech" webcam, the intake and trigger motors and the
 * flower ramp servos. The team's hardware setup also asks for the pollen gate servo, though nothing here moves it.
 */
@TeleOp(name = "Element Vision Test", group = "Tests")
public class ElementVisionTest extends OpMode {
    // Pedro's top speed here; flat out is about 72. Pedro's power is in proportion to this, so with a much
    // lower one the robot may not get rolling at all.
    static final double BALL_SPEED_INCHES_PER_SECOND = 24; // was 16
    private static final double STICK_SCALE = 0.35; // full stick gives this much power
    private static final double AIM_INCHES = 1.5; // a ball less far than this from where it seemed to be is not worth a new path
    private static final double ROOM_TO_TURN_INCHES = 2.5; // by the map: the robot can be an inch or two from where it believes it is
    static final double PICKUP_INCHES = 18; // a ball this close to the camera is about to go under it
    static final double INTAKE_KEEP_ON_SECONDS = 2; // how long the intake stays on after its last reason to run
    private static final double MOVING_INCHES = 2; // in StuckTimer.SECONDS: less while Pedro drives means blocked
    private static final double NEARLY_THERE_INCHES = 4; // slowing down at the end of the path is not blocked,
    private static final double CREEPING_INCHES = 0.5; // but less than this is, there and while it turns on the spot
    static final String BLOCKED = "BLOCKED: the robot is not moving (let go of A)";
    // Bumped into something (a hive, a wall, a robot): back away and look again, up to MAX_BACK_OFFS times.
    static final double BACK_OFF_SECONDS = 0.7;
    static final double BACK_OFF_POWER = 0.3;
    static final int MAX_BACK_OFFS = 3;
    static final String BACKING_OFF = "bumped into something: backing away";
    static final String LOOKING_ELSEWHERE = "nothing here: going to look from another place";
    static final String NO_PICTURES = "NO CAMERA PICTURES: check the webcam and its cable";
    private static final double CAMERA_STOPPED_SECONDS = 5; // since the last picture was taken; long, as nobody has timed the model on the robot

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
    protected final PoseHistory poses = new PoseHistory();
    private final KnownBalls known = new KnownBalls();
    private final SearchTurn turn = new SearchTurn();
    private final Lookouts lookouts = new Lookouts();
    private final StuckTimer stuck = new StuckTimer();
    private boolean blocked = false; // until A is let go
    private final RouteFinder routes = new RouteFinder();
    private double blockedSinceSeconds = Double.NaN;
    private int backOffs = 0; // in a row, without a drive that got where it was going
    private boolean wasDriving = false;
    private String driveReason = "driving to the ball";
    private Pose driveEnd;
    private double[] goingFor; // {x, y} on the field of the ball it is turning or driving to, or null
    final BallsLeftAlone leftAlone = new BallsLeftAlone();
    private boolean madeRoom = false; // the last drive was only to get room to turn
    private boolean yWasDown = false;
    private int photosSaved = 0;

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
        savePhotoOnY();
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
        poses.record(System.nanoTime() / 1e9, follower.pose());
        boolean isNewPicture = known.update(vision, follower.pose(), poses);
        afterFollowerUpdate(follower);
        double now = clock.seconds();
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);
        boolean driverIsDriving = isDriverDriving();

        stopIfTakenOverOrBlocked(follower, driverIsDriving, now);
        boolean gotThere = wasDriving && !follower.isBusy() && !blocked && gamepad1.a && !driverIsDriving;
        if (gotThere && !madeRoom) {
            if (goingFor != null || PickupGeometry.isAt(follower.pose(), driveEnd)) {
                backOffs = 0; // not when Pedro ends a drive that never got there, or it would go on trying for good
            }
            leftAlone.robotMoved();
            if (goingFor != null && PickupGeometry.isTaken(follower.pose(), goingFor)) {
                leftAlone.droveOver(goingFor, isCountingBalls());
                droveOverABall();
            } else if (goingFor != null) {
                leftAlone.giveUpOn(goingFor);
                blocked = true; // something kept it just short of the ball
            }
            goingFor = null;
        }
        if (isNewPicture && follower.isBusy() && goingFor != null) {
            aimAgain(follower, now);
        }
        wasDriving = follower.isBusy();
        String doing = driveReason;
        Pose goal = destination(follower.pose());
        if (driverIsDriving || !gamepad1.a) {
            resetSearch();
            blocked = false;
            backOffs = 0;
            blockedSinceSeconds = Double.NaN;
            leftAlone.forget();
            madeRoom = false;
            stuck.restart(follower.pose(), now);
            drivetrain.simpleDrive(axial * STICK_SCALE, lateral * STICK_SCALE, yaw * STICK_SCALE);
            doing = driverIsDriving ? "driver" : "waiting (hold A to find a ball)";
        } else if (blocked) {
            doing = backAway(follower, now);
        } else if (!follower.isBusy() && goal != null && !PickupGeometry.isAt(follower.pose(), goal)) {
            if (!driveTo(follower, goal, "driving to the shooting spot", now) && !makeRoom(follower, now)) {
                blocked = true; // backAway takes over next loop
            }
            doing = driveReason;
        } else if (!follower.isBusy() && (standStillReason() != null || !hasPictures())) {
            resetSearch();
            stuck.restart(follower.pose(), now);
            follower.manual(0, 0, 0);
            doing = standStillReason() != null ? standStillReason() : NO_PICTURES;
        } else if (!follower.isBusy()) {
            doing = lookForBall(follower, now);
        }
        boolean intakeOn = runIntake(follower.isBusy(), now);
        savePhotoOnY();

        showBall();
        telemetry.addData("doing", doing);
        telemetry.addData("intake", intakeOn ? "on" : "off");
        telemetry.addData("route", routes.last);
        telemetry.addData("pollen it knows of", known.pollen().size());
        telemetry.addData("pollen it gave up on for now", leftAlone.count());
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

    /** True once the current search has turned all the way round and it still knows of no ball it can get to from here. */
    protected boolean searchedAllRound(Pose here) {
        return turn.isAllRound() && known.best(here, leftAlone, null) == null;
    }

    /** True if the robot can tell whether a ball went in. */
    protected boolean isCountingBalls() {
        return false;
    }

    /** The robot has just driven its intake over where a ball was. */
    protected void droveOverABall() {
    }

    /**
     * Blocked: get out from beside a hive, flower or wall, or else reverse for a moment, and go on. After MAX_BACK_OFFS in
     * a row, stop until A is let go.
     */
    private String backAway(Follower follower, double now) {
        if (backOffs >= MAX_BACK_OFFS) {
            follower.manual(0, 0, 0);
            return BLOCKED;
        }
        if (Double.isNaN(blockedSinceSeconds)) {
            if (makeRoom(follower, now)) { // reversing could push it along the hive's leg, or into it
                backOffs++;
                blocked = false;
                return driveReason;
            }
            blockedSinceSeconds = now;
        }
        if (now - blockedSinceSeconds < BACK_OFF_SECONDS) {
            follower.manual(-BACK_OFF_POWER, 0, 0);
            return BACKING_OFF;
        }
        follower.manual(0, 0, 0);
        backOffs++;
        blocked = false;
        madeRoom = false;
        blockedSinceSeconds = Double.NaN;
        resetSearch();
        stuck.restart(follower.pose(), now);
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
        Pose here = follower.pose();
        boolean nearlyThere = Math.hypot(here.x() - driveEnd.x(), here.y() - driveEnd.y()) < NEARLY_THERE_INCHES;
        boolean stopped = stuck.isStuck(here, nearlyThere ? CREEPING_INCHES : MOVING_INCHES, now);
        if (stopped && !PickupGeometry.isAt(here, driveEnd)) { // or it is as good as there: Pedro can wait for the last bit for ever
            blocked = true;
            if (goingFor != null) {
                leftAlone.giveUpOn(goingFor);
            }
        }
        if (stopped || !gamepad1.a || driverIsDriving) {
            follower.stop();
        }
    }

    /** A is held and Pedro is not driving: go to the ball it can have soonest, or turn on the spot to find one. */
    private String lookForBall(Follower follower, double now) {
        Pose here = follower.pose();
        if (!turn.hasStarted()) {
            stuck.restart(here, now);
        }
        turn.update(here.heading());
        double[] ball = known.best(here, leftAlone, goingFor);
        goingFor = ball;
        if (ball == null) {
            return turnToSearch(follower, here, now);
        }
        if (driveToBall(follower, ball, now)) {
            return driveReason;
        }
        double power = Math.signum(PickupGeometry.degreesToTheLeft(here, ball)) * SearchTurn.POWER;
        return turnOnTheSpot(follower, here, power, "turning to a ball", now);
    }

    /** Returns false, and doesn't, if the robot has to turn to the ball on the spot first. */
    private boolean driveToBall(Follower follower, double[] ball, double now) {
        Path way = routes.overBall(follower.pose(), ball);
        if (way == null) {
            return false;
        }
        startDrive(follower, way, way.endPose(), "driving to the ball", now);
        goingFor = ball;
        return true;
    }

    /**
     * On the way to a ball, with a new picture: goes to where the ball turns out to be, or to one it can have sooner.
     * If it couldn't take the ball there from this side, it goes on to where the ball seemed to be: that is near enough
     * for the next picture to be a better one, and often for the intake too.
     */
    private void aimAgain(Follower follower, double now) {
        Pose here = follower.pose();
        if (Math.hypot(goingFor[0] - here.x(), goingFor[1] - here.y()) < PickupGeometry.RUN_IN_INCHES) {
            return;
        }
        double[] ball = known.bestOnTheWay(here, leftAlone, goingFor);
        boolean isWhereItSeemed = ball != null && Math.hypot(ball[0] - goingFor[0], ball[1] - goingFor[1]) < AIM_INCHES;
        if (!isWhereItSeemed && (ball == null || !driveToBall(follower, ball, now) && !BallsLeftAlone.isSame(ball, goingFor))) {
            follower.stop(); // lookForBall goes on from here
        }
    }

    private double pictureAgeSeconds() {
        return System.nanoTime() / 1e9 - vision.getPictureSeconds();
    }

    /** False before the first picture, and once the camera has stopped: then it would drive round on old ones. */
    private boolean hasPictures() {
        return pictureAgeSeconds() < CAMERA_STOPPED_SECONDS; // not a number before the first
    }

    /** Sends Pedro to a spot by a route from Bass. Returns false, and doesn't, if there is no clear way from here. */
    private boolean driveTo(Follower follower, Pose spot, String reason, double now) {
        Path way = routes.around(drivetrain, follower.pose(), spot, known.nectar());
        if (way == null) {
            return false;
        }
        startDrive(follower, way, spot, reason, now);
        return true;
    }

    /** Moves, without turning, to where there is room to turn. Returns false, and doesn't, if there is room here. */
    private boolean makeRoom(Follower follower, double now) {
        Pose here = follower.pose();
        double[] place = FieldObstacles.roomToTurn(here.x(), here.y());
        if (madeRoom || Math.hypot(place[0] - here.x(), place[1] - here.y()) < 1) {
            return false;
        }
        Pose spot = poseFactory.of(place[0], place[1], Math.toDegrees(here.heading()));
        routes.last = "straight, to get room to turn";
        startDrive(follower, Paths.line(here, spot).constant(here), spot, "too close to something: making room", now);
        madeRoom = true;
        return true;
    }

    /** Drives to where it can get to one of the balls it knows of. Returns false, and doesn't, if there is no such place. */
    private boolean goRound(Follower follower, double now) {
        Pose place = leftAlone.placeToTakeOneFrom(follower.pose(), known.pollen(), known.nectar());
        return place != null && driveTo(follower, place, "going round to a ball", now);
    }

    /** Drives to another place to look from. Returns false, and doesn't, if there is no way there; the next time it tries another. */
    private boolean lookElsewhere(Follower follower, double now) {
        return driveTo(follower, lookouts.next(follower.pose()), LOOKING_ELSEWHERE, now);
    }

    private void startDrive(Follower follower, Path way, Pose end, String reason, double now) {
        resetSearch();
        if (!follower.isBusy() && (driveEnd == null || !PickupGeometry.isAt(end, driveEnd))) {
            stuck.restart(follower.pose(), now); // time to get going, but only once if it keeps starting the same drive
        }
        driveReason = reason;
        driveEnd = end;
        madeRoom = false;
        follower.follow(way);
    }

    /** Keeps turning on the spot until a ball is seen; after a full turn, goes to look from somewhere else. */
    private String turnToSearch(Follower follower, Pose here, double now) {
        if (searchedAllRound(here) && destination(here) == null) { // or loop() sends it there next
            if (goRound(follower, now) || lookElsewhere(follower, now)) {
                return driveReason;
            }
            resetSearch();
        }
        Pose then = poses.at(vision.getNextPictureSeconds());
        double power = SearchTurn.power(PickupGeometry.headingChangeDegrees(then.heading(), here.heading()));
        return turnOnTheSpot(follower, here, power, "turning to look for a ball", now);
    }

    /** More than 0 is to the left. Stops if the robot is not turning, as when something is in the way. */
    private String turnOnTheSpot(Follower follower, Pose here, double power, String doing, double now) {
        if (FieldObstacles.roomAround(here.x(), here.y()) < ROOM_TO_TURN_INCHES && makeRoom(follower, now)) {
            return driveReason; // its corners would hit something
        }
        if (Math.abs(power) < SearchTurn.POWER) { // slow on purpose, for the camera
            stuck.restart(here, now);
        }
        if (stuck.isStuck(here, CREEPING_INCHES, now)) {
            blocked = true; // backAway takes over next loop
            follower.manual(0, 0, 0);
            return BACKING_OFF;
        }
        follower.manual(0, 0, power);
        return doing;
    }

    private void resetSearch() {
        goingFor = null;
        turn.reset();
    }

    /** Returns whether the intake is on. */
    private boolean runIntake(boolean drivingToBall, double now) {
        boolean ballIsClose = isCloseEnoughToPickUp(vision.elementDetected(), vision.getElementDistanceInches());
        intakeOffSeconds = intakeOffSeconds(intakeOffSeconds, now, drivingToBall || ballIsClose);
        boolean intakeOn = now < intakeOffSeconds;
        intake.updateIntake(isFeeding(), intakeOn, false);
        return intakeOn;
    }

    /** Press Y to save what the camera sees, for training the ball model (pull_from_robot.sh copies them). */
    private void savePhotoOnY() {
        if (gamepad1.y && !yWasDown && vision.savePhoto()) {
            photosSaved++;
        }
        yWasDown = gamepad1.y;
        telemetry.addData("photos saved (Y)", photosSaved);
    }

    private void showBall() {
        telemetry.addData("ball", vision.elementDetected() ? vision.getElementColor() : "none");
        telemetry.addData("tx (deg, + is right)", vision.getElementDeltaX());
        telemetry.addData("distance (in)", vision.getElementDistanceInches());
        telemetry.addData("camera picture is (s) old", "%.2f", pictureAgeSeconds());
        telemetry.addData("nectar seen (steering clear)", vision.getNectarCount());
    }

    /** True when the camera sees a ball near enough that it is about to go under the camera. */
    static boolean isCloseEnoughToPickUp(boolean ballDetected, double distanceInches) {
        return ballDetected && distanceInches <= PICKUP_INCHES;
    }

    /** When the intake should switch off: a moment after the last time there was a reason to run it. */
    static double intakeOffSeconds(double currentOffSeconds, double nowSeconds, boolean hasReasonToRun) {
        return hasReasonToRun ? nowSeconds + INTAKE_KEEP_ON_SECONDS : currentOffSeconds;
    }

    /** A moved stick takes over, also with A held. */
    protected boolean isDriverDriving() {
        return applyDeadband(gamepad1.left_stick_x) != 0.0 || applyDeadband(gamepad1.left_stick_y) != 0.0
                || applyDeadband(gamepad1.right_stick_x) != 0.0;
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}
