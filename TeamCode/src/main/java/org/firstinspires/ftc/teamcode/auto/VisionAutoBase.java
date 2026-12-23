package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BallVision;
import org.firstinspires.ftc.teamcode.robot.BallVisionConfig;
import org.firstinspires.ftc.teamcode.robot.helperClasses.AutoBudget;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallAssist;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallRoute;
import org.firstinspires.ftc.teamcode.robot.helperClasses.CycleTimer;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Shoots the preload, then makes trips: find POLLEN, collect it, shoot it, until only parking time is left.
 * Goes to the garden like the other autos whenever the camera can't find anything.
 * With no working camera at the start it runs the same routine as "Full Auto" instead (see Baseline).
 * VisionAutoSimTest plays whole matches with this code. Run it after changing anything here.
 */
public abstract class VisionAutoBase extends AutoBase {
    private static final double AUTO_SECONDS = 30;
    private static final double EXTRA_DRIVE_SECONDS = 1.5;
    private static final double SAME_PLACE = 12; // inches

    final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime sinceRetarget = new ElapsedTime();
    // Ball id -> inches {to the ball, from the ball to the shooting spot}, from the path planner
    private final Map<Integer, double[]> plannedLegs = new HashMap<>();
    BallVision vision;
    AutoBudget budget;
    Pose shootSpot; // where this trip's load gets shot from
    private FixedSources sources;
    private BallRoute route;
    private Pose ourSide;

    private boolean plannerWorks = true;
    private double slowestPlanMs = 0;
    private boolean foundNothing = false;
    private Pose emptyLookAt; // where the last look that found nothing was taken from
    private BallMap.Ball target;
    private int countBefore;

    @Override
    public void init() {
        super.init();
        prepare(new BallVision(hardwareMap, "auto" + ALLIANCE));
    }

    /** Separate from init() so the match simulation can hand in a pretend camera. */
    void prepare(BallVision ballVision) {
        vision = ballVision;
        budget = new AutoBudget(AUTO_SECONDS, BallVisionConfig.SHOOT_SECONDS,
                BallVisionConfig.SPARE_SECONDS, BallVisionConfig.DRIVE_SPEED);
        route = new BallRoute(BallVisionConfig.DRIVE_SPEED, BallVisionConfig.SECONDS_PER_BALL,
                BallVisionConfig.SHOOT_SECONDS);
        ourSide = p.of(35, 70.75, 0); // the middle of our half
        shootSpot = shootGardenSideInside;
        sources = new FixedSources(this);
    }

    @Override
    public void init_loop() {
        vision.prepareCamera();
        telemetry.addData("ball vision", vision.getStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        super.start();
    }

    @Override
    public void loop() {
        // Before super.loop(), which is what sends telemetry. While collecting by sight the intake is always on.
        stageHint = !intakeWanted || !vision.isLooking() ? null : target == null ? CycleTimer.FIND
                : drivetrain.follower.isBusy() ? CycleTimer.DRIVE : CycleTimer.INTAKE;
        telemetry.addData("ball vision", vision.getStatus());
        telemetry.addData("target ball", target == null
                ? "none" : String.format("%.1f, %.1f", target.x, target.y));
        super.loop();
        Pose pose = drivetrain.follower.pose();
        vision.update(pose.x(), pose.y(), drivetrain.getRobotHeading(),
                drivetrain.getRobotAngularVelocity(), storage.getAmt(), ALLIANCE);
    }

    @Override
    public void stop() {
        super.stop(); // motors off first, closing the camera takes a moment
        vision.close();
    }

    @Override
    protected Command autoRoutine() {
        return lazy(() -> BallVisionConfig.BASELINE_WITHOUT_CAMERA && vision.getProblem() != null
                ? sequential(run(() -> note("baseline", "no camera: " + vision.getProblem(), false)), Baseline.routine(this))
                : sequential(driveBackToShoot(), shootCycle(), trips(), toParkBottom(), end()));
    }

    /**
     * Keeps making trips while there's time for another one. A trip that ends empty-handed because
     * time ran short leaves the robot away from the shooting spot with mustGoBack() still true;
     * without that check here the next trip would end at once, and the one after, forever.
     */
    private Command trips() {
        return lazy(() -> secondsToCollect() < BallVisionConfig.MIN_TRIP_SECONDS || mustGoBack()
                ? nothing()
                : sequential(collect(), lazy(() -> storage.getAmt() > 0
                        ? sequential(shootWhatWeHave(), trips()) : nothing())));
    }

    /** The garden gives a full load in one stop, so it comes first. Then the flowers, then balls it can see. */
    private Command collect() {
        return lazy(() -> sources.gardenComesFirst()
                ? sequential(sources.collectFromGarden(), lazy(() -> sources.gardenIsDry && !isFull()
                        && !mustGoBack() ? collectElsewhere() : nothing()))
                : collectElsewhere());
    }

    private Command collectElsewhere() {
        return lazy(() -> {
            FixedSources.Flower flower = sources.nextFlower();
            return flower != null ? sources.collectFromFlower(flower) : sequential(collectSeenBalls(),
                    lazy(() -> sources.shouldUseGarden() ? sources.collectFromGarden() : nothing()));
        });
    }

    private Command shootWhatWeHave() {
        return lazy(() -> storage.getAmt() > 0
                ? sequential(driveBackToShoot(), shootCycle())
                : nothing());
    }

    /** Keeps looking on the way, so balls it passes are remembered for the next trip. */
    private Command driveBackToShoot() {
        return sequential(
                run(() -> {
                    if (BallVisionConfig.LOOK_WHILE_DRIVING) {
                        vision.look();
                    }
                }),
                lazy(() -> driveToLinear(shootSpot, 7)),
                run(vision::pause)
        );
    }

    private Command collectSeenBalls() {
        return sequential(
                run(() -> {
                    shootSpot = sources.nearestShootSpot();
                    foundNothing = false;
                    intakeWanted = true;
                    vision.look();
                }),
                Groups.loop(sequential(chooseBall(), driveToBall(), checkPickup()))
                        .until(() -> foundNothing || isFull() || mustGoBack()),
                run(() -> {
                    intakeWanted = false;
                    target = null;
                    vision.pause();
                })
        );
    }

    /**
     * Picks the first ball of the best route. If none is known, looks in two directions on our side.
     * A look only counts time while the robot is steady enough for pictures to be used: timed from the
     * start of the turn, most of a look was spent turning and a ball needed more pictures than it got.
     */
    private Command chooseBall() {
        final ElapsedTime total = new ElapsedTime();
        final ElapsedTime steady = new ElapsedTime();
        final boolean[] lookedLeft = {false};
        final boolean[] skipLook = {false};
        return Command.build()
                .setStart(() -> {
                    total.reset();
                    steady.reset();
                    lookedLeft[0] = false;
                    target = null;
                    plannedLegs.clear(); // the robot has moved since they were worked out
                    vision.look();
                    skipLook[0] = !planNextBall() && lookedHereForNothing();
                    if (target == null && !skipLook[0]) {
                        turnToOurSide(0);
                    }
                })
                .setExecute(() -> {
                    if (skipLook[0]) {
                        return;
                    }
                    if (Math.abs(drivetrain.getRobotAngularVelocity()) > BallVisionConfig.MAX_TURN_RATE) {
                        steady.reset();
                    }
                    if (!planNextBall() && !lookedLeft[0] && lookIsOver(steady, total, 1)) {
                        lookedLeft[0] = true;
                        steady.reset();
                        turnToOurSide(BallVisionConfig.LOOK_SWEEP_DEGREES);
                    }
                })
                .setDone(() -> skipLook[0] || target != null || vision.getProblem() != null
                        || (lookedLeft[0] && lookIsOver(steady, total, 2)))
                .setEnd(endCondition -> {
                    foundNothing = target == null;
                    if (foundNothing && !skipLook[0] && vision.getProblem() == null) {
                        emptyLookAt = drivetrain.follower.pose();
                    }
                });
    }

    /** True if a look from about here has already come up with nothing to collect. Looking again costs a garden ball or two. */
    private boolean lookedHereForNothing() {
        return emptyLookAt != null && distance(drivetrain.follower.pose(), emptyLookAt) < SAME_PLACE;
    }

    /** @param looks how many looks there have been, so a robot that never settles can't look forever */
    private boolean lookIsOver(ElapsedTime steady, ElapsedTime total, int looks) {
        double perLook = vision.secondsPerLook();
        return steady.seconds() > perLook
                || total.seconds() > looks * (perLook + BallVisionConfig.MAX_SETTLE_SECONDS);
    }

    private void turnToOurSide(double extraDegrees) {
        Pose pose = drivetrain.follower.pose();
        drivetrain.follower.hold(PoseFactory.degrees().of(pose.x(), pose.y(),
                directionTo(pose, ourSide.x(), ourSide.y()) + extraDegrees));
    }

    private boolean planNextBall() {
        if (target != null) {
            return true;
        }
        long started = System.nanoTime();
        List<BallMap.Ball> best = bestRoute(drivetrain.follower.pose());
        slowestPlanMs = Math.max(slowestPlanMs, (System.nanoTime() - started) / 1e6);
        if (best.isEmpty()) {
            return false;
        }
        target = best.get(0);
        vision.note("target", target.x, target.y,
                String.format("first of %d, slowest planning %.0f ms", best.size(), slowestPlanMs), true);
        return true;
    }

    private List<BallMap.Ball> bestRoute(Pose pose) {
        double[] start = {pose.x(), pose.y()};
        double[] home = {shootSpot.x(), shootSpot.y()};
        if (BallVisionConfig.PLAN_AROUND_OBSTACLES && plannerWorks) {
            try {
                return route.best(vision.balls(), start, plannedLegs(pose), storage.getAmt(),
                        BallVisionConfig.CAPACITY, secondsToCollect());
            } catch (RuntimeException e) {
                plannerWorks = false; // the planner is a library: if it fails here, carry on without it
                note("planner failed", e.toString(), false);
            }
        }
        return route.best(vision.balls(), start, BallRoute.straight(start, home), storage.getAmt(),
                BallVisionConfig.CAPACITY, secondsToCollect());
    }

    /** Real driving distances around obstacles. A ball the planner can't reach is left alone. */
    private BallRoute.Legs plannedLegs(final Pose pose) {
        return new BallRoute.Legs() {
            @Override
            public double fromStart(BallMap.Ball ball) {
                return planned(pose, ball)[0];
            }

            @Override
            public double toHome(BallMap.Ball ball) {
                return planned(pose, ball)[1];
            }
        };
    }

    private double[] planned(Pose pose, BallMap.Ball ball) {
        double[] legs = plannedLegs.get(ball.id);
        if (legs == null) {
            Pose stop = intakePose(pose, ball);
            legs = new double[] {
                    drivetrain.pathLength(pose, stop, bassPlanner),
                    drivetrain.pathLength(stop, shootSpot, bassPlanner)
            };
            plannedLegs.put(ball.id, legs);
        }
        return legs;
    }

    /** Drives to the target and changes course if the ball turns out to be somewhere else. */
    private Command driveToBall() {
        final ElapsedTime timer = new ElapsedTime();
        final double[] timeLimit = {0};
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    countBefore = storage.getAmt();
                    if (target == null) {
                        return;
                    }
                    if (!BallVisionConfig.LOOK_WHILE_DRIVING) {
                        vision.pause();
                    }
                    Pose pose = drivetrain.follower.pose();
                    timeLimit[0] = EXTRA_DRIVE_SECONDS
                            + Math.hypot(target.x - pose.x(), target.y - pose.y()) / BallVisionConfig.DRIVE_SPEED;
                    steerTo(target);
                })
                .setExecute(this::followTarget)
                .setDone(() -> target == null || pickedUp() || vision.find(target.id) == null
                        || !drivetrain.follower.isBusy() || timer.seconds() > timeLimit[0])
                .setEnd(endCondition -> drivetrain.follower.stop());
    }

    private void followTarget() {
        BallMap.Ball now = target == null ? null : vision.find(target.id);
        if (now == null || sinceRetarget.seconds() < BallVisionConfig.RETARGET_SECONDS
                || Math.hypot(now.x - target.x, now.y - target.y) < BallVisionConfig.RETARGET_DISTANCE) {
            return;
        }
        target = now;
        vision.note("retarget", now.x, now.y, "", false);
        steerTo(now);
    }

    private void steerTo(BallMap.Ball ball) {
        sinceRetarget.reset();
        Pose pose = drivetrain.follower.pose();
        Pose goal = intakePose(pose, ball);
        Path path = drivetrain.bassToPath(pose, goal, bassPlanner);
        if (path == null) {
            vision.note("no path", ball.x, ball.y, "skipping it", false);
            vision.skip(ball);
            target = null;
            drivetrain.follower.stop();
            return;
        }
        drivetrain.follower.follow(path.linear(pose, goal));
    }

    /** Waits for the beam break. If nothing came in, pushes forward once, then gives up on that ball. */
    private Command checkPickup() {
        return sequential(
                waitForPickup(BallVisionConfig.PICKUP_WAIT_SECONDS),
                lazy(() -> stillThere()
                        ? sequential(
                                run(() -> vision.note("retry", target.x, target.y, "", false)),
                                move(BallVisionConfig.RETRY_PUSH),
                                waitForPickup(BallVisionConfig.RETRY_SECONDS),
                                lazy(() -> stillThere() ? giveUp() : nothing()))
                        : nothing())
        );
    }

    private Command waitForPickup(double seconds) {
        final ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setDone(() -> !stillThere() || timer.seconds() > seconds);
    }

    /** Moves straight forward, or backward if negative, without waiting for it to finish. */
    private Command move(double inches) {
        return run(() -> {
            Pose pose = drivetrain.follower.pose();
            double heading = pose.heading();
            drivetrain.follower.hold(PoseFactory.degrees().of(
                    pose.x() + inches * Math.cos(heading),
                    pose.y() + inches * Math.sin(heading),
                    Math.toDegrees(heading)));
        });
    }

    /** Skips this ball for good and backs up, because the camera can't see right in front of the intake. */
    private Command giveUp() {
        return sequential(
                run(() -> {
                    vision.note("missed", target.x, target.y, "skipping it", true);
                    vision.skip(target);
                }),
                move(-BallVisionConfig.BACK_UP),
                lazy(() -> waitMs((BallVisionConfig.BACK_UP_SECONDS + vision.secondsPerLook()) * 1000)
                        .until(() -> !vision.balls().isEmpty()))
        );
    }

    /** True if we were after a ball, it hasn't come in, and the camera hasn't seen that it's gone. */
    private boolean stillThere() {
        return target != null && !pickedUp() && vision.find(target.id) != null;
    }

    private boolean pickedUp() {
        return storage.getAmt() > countBefore;
    }

    boolean isFull() {
        return storage.getAmt() >= BallVisionConfig.CAPACITY;
    }

    double secondsToCollect() {
        return sources.secondsToCollect(shootSpot);
    }

    boolean mustGoBack() {
        return budget.mustGoBack(autoTimer.seconds(),
                distance(drivetrain.follower.pose(), shootSpot), distance(shootSpot, parkBottom));
    }

    void note(String event, String detail, boolean withPhoto) {
        Pose pose = drivetrain.follower.pose();
        vision.note(event, pose.x(), pose.y(), detail, withPhoto);
    }

    private static Command nothing() {
        return instant(() -> { });
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    private static double directionTo(Pose from, double x, double y) {
        return Math.toDegrees(Math.atan2(y - from.y(), x - from.x()));
    }

    /**
     * Straight at the ball if the planner can get the robot there. If not (a ball beside the hive wall
     * is inside the planner's keep-out), from another side, staying on our half.
     */
    private Pose intakePose(Pose robotPose, BallMap.Ball ball) {
        double reach = BallVisionConfig.INTAKE_REACH;
        double[] spot = BallAssist.intakeSpot(ball, robotPose.x(), robotPose.y(), reach);
        if (BallVisionConfig.TRY_OTHER_SIDES && BallVisionConfig.PLAN_AROUND_OBSTACLES && !canDriveTo(robotPose, spot)) {
            double[] other = BallAssist.otherIntakeSpot(ball, robotPose.x(), robotPose.y(), reach,
                    side -> BallVisionConfig.isOurs(side[0], side[1], ALLIANCE) && canDriveTo(robotPose, side));
            spot = other == null ? spot : other;
        }
        return PoseFactory.degrees().of(spot[0], spot[1], spot[2]);
    }

    /** True when the planner is off or broken too, so a planner fault never stops the robot going straight in. */
    private boolean canDriveTo(Pose robotPose, double[] spot) {
        if (!plannerWorks) {
            return true;
        }
        try {
            Pose stop = PoseFactory.degrees().of(spot[0], spot[1], spot[2]);
            return !Double.isInfinite(drivetrain.pathLength(robotPose, stop, bassPlanner));
        } catch (RuntimeException e) {
            plannerWorks = false;
            note("planner failed", e.toString(), false);
            return true;
        }
    }
}
