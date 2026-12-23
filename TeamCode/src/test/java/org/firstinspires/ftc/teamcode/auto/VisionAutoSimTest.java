package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.BallVision;
import org.firstinspires.ftc.teamcode.robot.BallVisionConfig;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallLocator;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.robot.helperClasses.RunLog;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Plays whole 30-second autos with the real auto code and a pretend robot, field and camera.
 * It runs in real time, so it takes about a minute:
 *   ./gradlew :TeamCode:testDebugUnitTest --tests '*VisionAutoSimTest'
 * Each match's log is saved in TeamCode/build/sim-logs, in the format the robot writes.
 * The pretend robot drives in straight lines and its camera never makes mistakes, so passing
 * here shows the decisions are right, not that the real robot will pick balls up.
 */
public class VisionAutoSimTest {
    private static final double DRIVE_SPEED = 40;  // in/s
    private static final double TURN_SPEED = 180;  // degrees/s
    private static final double SECONDS_PER_PICTURE = 0.12;
    private static final double SECONDS_PER_SHOT = 0.4;
    private static final double INTAKE_CATCHES_WITHIN = 2.5;
    private static final double[] HALF_VIEW = {0.389, 0.292}; // Logitech C270
    private static final double[] WALL = {39, 63, 55, 79};    // x1, y1, x2, y2 the robot's centre can't enter
    private static final double ROBOT_HALF_WIDTH = 9;

    static class Auto extends VisionAutoBase {
        boolean finished = false;

        Auto() {
            ALLIANCE = RobotConfig.AllianceColor.RED;
        }

        @Override
        public Command end() {
            return run(() -> finished = true);
        }
    }

    private final PoseFactory poses = PoseFactory.degrees();
    private final List<double[]> balls = new ArrayList<>();
    private final List<double[]> stuckBalls = new ArrayList<>(); // the intake never gets these in
    private final List<Double> collected = new ArrayList<>();    // x of each ball, in the order they came in
    private final double[] robot = {54.873, 6.108, 90};         // x, y, heading in degrees
    private final BallMap seenBalls = new BallMap(5, 3, 4, 12);
    private final BallLocator camera = new BallLocator(7, -20, 10, 0, 0);
    private final Random noise = new Random(1);

    private Auto auto;
    private RunLog log;
    private Pose goal;
    private Pose askedFor;
    private boolean driving = false;
    private boolean looking = false;
    private String cameraProblem;
    private int holding = 4;
    private int mostHeld = 4;
    private int scored = 0;
    private int noPath = 0;
    private double furthestX = 0;
    private double furthestY = 0;
    private double seconds = 0;
    private double lastPicture = 0;
    private double sinceShot = 0;

    /** Most of these matches are about chasing balls, so the flowers are off unless a test turns them on. */
    @Before
    public void chaseBallsOnly() {
        BallVisionConfig.USE_FLOWERS = false;
        BallVisionConfig.SOURCE_BALLS = 0;
    }

    @After
    public void restoreSettings() {
        BallVisionConfig.GARDEN_FIRST = true;
        BallVisionConfig.USE_FLOWERS = true;
        BallVisionConfig.SOURCE_BALLS = 4;
    }

    @Test
    public void fromARealStartItCollectsTheGardenThenTheParkFlower() throws Exception {
        BallVisionConfig.USE_FLOWERS = true;
        BallVisionConfig.SOURCE_BALLS = 4;
        for (int i = 0; i < 4; i++) {
            ball(6, 7.5);          // in front of the garden pickup point
            ball(50.0192, 133.46); // in front of the park flower pickup point
        }

        play("flowers", Double.MAX_VALUE);

        assertParkedInTime();
        assertEquals("the preload, the garden and the flower", 12, scored);
        assertTrue("nothing left behind", balls.isEmpty());
        assertTrue("stayed on its own half, got to x = " + furthestX,
                furthestX < BallVisionConfig.FIELD_SIZE / 2 - ROBOT_HALF_WIDTH);
    }

    @Test
    public void goesToTheGardenFirstThenChasesBallsOnceItIsDry() throws Exception {
        ball(6, 7.5); // the only ball the garden has
        ball(28, 76);
        ball(31, 80);

        play("garden-first", Double.MAX_VALUE);

        assertParkedInTime();
        assertEquals("the garden ball came in before any ball on the floor", Arrays.asList(6.0, 28.0, 31.0),
                collected.subList(0, Math.min(3, collected.size())));
        assertTrue("scored " + scored, scored >= 7);
    }

    @Test
    public void collectsAGroupAndLeavesTheBallsItShould() throws Exception {
        BallVisionConfig.GARDEN_FIRST = false;
        double[] stuck = ball(36, 58);
        stuckBalls.add(stuck);
        ball(28, 76);
        ball(31, 80);
        ball(25, 81);
        ball(22, 60);
        ball(30, 52);
        double[] theirs = ball(75, 60);
        double[] behindWall = ball(47, 71);

        play("group", Double.MAX_VALUE);

        assertParkedInTime();
        assertTrue("scored " + scored, scored >= 8);
        assertEquals("the only balls left are the three it must leave",
                Arrays.asList(stuck, theirs, behindWall), balls);
        assertEquals("never set off for a ball the planner can't reach", 0, noPath);
        assertTrue("stayed on its own half, got to x = " + furthestX,
                furthestX < BallVisionConfig.FIELD_SIZE / 2 - ROBOT_HALF_WIDTH);
    }

    @Test
    public void runsTheBaselineWhenThereIsNoCameraAtTheStart() throws Exception {
        cameraProblem = "the webcam is not plugged in";
        ball(6, 7.5);

        play("no-camera", 0);

        assertTrue("shot the preload, scored " + scored, scored >= 4);
        // Only the baseline goes up to the park flower, at y = 126. The vision routine stays below y = 95.
        assertTrue("went to the park flower, got to y = " + furthestY, furthestY > 115);
    }

    @Test
    public void goesToTheGardenWhenTheCameraDies() throws Exception {
        BallVisionConfig.GARDEN_FIRST = false;
        ball(28, 76);
        ball(31, 80);
        double[] inTheGarden = ball(6, 7.5);

        play("camera-dies", 8);

        assertParkedInTime();
        assertTrue("scored " + scored, scored >= 6);
        assertFalse("collected from the garden", balls.contains(inTheGarden));
    }

    private double[] ball(double x, double y) {
        double[] ball = {x, y};
        balls.add(ball);
        return ball;
    }

    private void assertParkedInTime() {
        assertTrue("finished", auto.finished);
        assertTrue("took " + seconds + " s", seconds < 30);
        assertTrue("parked", Math.hypot(robot[0] - auto.parkBottom.x(), robot[1] - auto.parkBottom.y()) < 2);
        assertEquals("nothing left in the robot", 0, holding);
        assertTrue("never held more than 4, held " + mostHeld, mostHeld <= BallVisionConfig.CAPACITY);
        assertFalse("intake off", auto.intakeWanted);
    }

    private void play(String name, double cameraDiesAt) throws Exception {
        log = new RunLog(new File("build/sim-logs/" + name + ".csv"));
        Scheduler.reset();
        auto = new Auto();
        auto.p = poses;
        auto.initPoses(poses);
        auto.telemetry = mock(Telemetry.class);
        auto.drivetrain = pretendDrivetrain();
        auto.storage = mock(Storage.class);
        when(auto.storage.getAmt()).thenAnswer(call -> holding);
        auto.turret = mock(Turret.class);
        when(auto.turret.goodTurretConfig()).thenReturn(true);
        auto.launcher = mock(PollenLauncher.class);
        when(auto.launcher.goodShooterConfig()).thenReturn(true);
        auto.robot = new RobotHardware();
        auto.robot.limelight = mock(Limelight3A.class);
        auto.hiveVision = mock(HiveVision.class);
        when(auto.hiveVision.getHiveTipState(any())).thenReturn(RobotConfig.TipState.GARDEN);
        auto.shooterConfig = mock(ShooterConfig.class);
        auto.trigger = mock(Trigger.class);
        auto.intake = mock(Intake.class);
        auto.prepare(pretendVision());

        auto.start();
        long startedAt = System.nanoTime();
        while (!auto.finished && seconds < 33) {
            auto.loop();
            Thread.sleep(10);
            double now = (System.nanoTime() - startedAt) / 1e9;
            double passed = now - seconds;
            seconds = now;
            if (seconds > cameraDiesAt) {
                cameraProblem = "camera ERROR";
            }
            drive(passed);
            collect();
            shoot(passed);
            takePicture();
        }
        log.close();
    }

    private Drivetrain pretendDrivetrain() {
        Follower follower = mock(Follower.class);
        Drivetrain.follower = follower;
        when(follower.pose()).thenAnswer(call -> poses.of(robot[0], robot[1], robot[2]));
        when(follower.isBusy()).thenAnswer(call -> driving);
        doAnswer(call -> setGoal(askedFor, true)).when(follower).follow(any());
        doAnswer(call -> setGoal(call.getArgument(0), false)).when(follower).hold(any(Pose.class));
        doAnswer(call -> setGoal(null, false)).when(follower).stop();

        Path path = mock(Path.class);
        when(path.linear(any(Pose.class), any(Pose.class))).thenReturn(path);
        when(path.tangent()).thenReturn(path);
        Drivetrain drivetrain = mock(Drivetrain.class);
        when(drivetrain.getRobotHeading()).thenAnswer(call -> robot[2]);
        when(drivetrain.followPath(any(Path.class), anyDouble())).thenCallRealMethod();
        when(drivetrain.bassToPath(any(), any(), any())).thenAnswer(call -> {
            Pose end = call.getArgument(1);
            if (inWall(end)) {
                return null;
            }
            askedFor = end;
            return path;
        });
        when(drivetrain.pathLength(any(), any(), any())).thenAnswer(call -> {
            Pose start = call.getArgument(0);
            Pose end = call.getArgument(1);
            return inWall(start) || inWall(end) ? Double.POSITIVE_INFINITY
                    : Math.hypot(end.x() - start.x(), end.y() - start.y());
        });
        return drivetrain;
    }

    private Object setGoal(Pose pose, boolean nowDriving) {
        goal = pose;
        driving = nowDriving;
        return null;
    }

    private static boolean inWall(Pose pose) {
        return pose.x() > WALL[0] && pose.x() < WALL[2] && pose.y() > WALL[1] && pose.y() < WALL[3];
    }

    /** Stands in for BallVision: the real ball memory, fed by a camera that sees the pretend field. */
    private BallVision pretendVision() {
        BallVision vision = mock(BallVision.class);
        doAnswer(call -> looking = true).when(vision).look();
        doAnswer(call -> looking = false).when(vision).pause();
        when(vision.getProblem()).thenAnswer(call -> cameraProblem);
        when(vision.getStatus()).thenAnswer(call -> cameraProblem == null ? "looking" : cameraProblem);
        when(vision.secondsPerLook()).thenReturn(BallVisionConfig.LOOK_SECONDS);
        when(vision.balls()).thenAnswer(call ->
                cameraProblem == null ? seenBalls.balls() : new ArrayList<BallMap.Ball>());
        when(vision.find(anyInt())).thenAnswer(call -> seenBalls.get(call.<Integer>getArgument(0)));
        doAnswer(call -> {
            seenBalls.skip(call.getArgument(0));
            return null;
        }).when(vision).skip(any());
        doAnswer(call -> {
            String event = call.getArgument(0);
            noPath += event.equals("no path") ? 1 : 0;
            log.add(event, call.<Double>getArgument(1), call.<Double>getArgument(2), call.getArgument(3));
            return null;
        }).when(vision).note(any(), anyDouble(), anyDouble(), any(), org.mockito.ArgumentMatchers.anyBoolean());
        return vision;
    }

    private void drive(double passed) {
        furthestX = Math.max(furthestX, robot[0]);
        furthestY = Math.max(furthestY, robot[1]);
        if (goal == null) {
            return;
        }
        double dx = goal.x() - robot[0];
        double dy = goal.y() - robot[1];
        double left = Math.hypot(dx, dy);
        double step = Math.min(left, DRIVE_SPEED * passed);
        if (left > 1e-6) {
            robot[0] += dx / left * step;
            robot[1] += dy / left * step;
        }
        double turn = Math.IEEEremainder(Math.toDegrees(goal.heading()) - robot[2], 360);
        robot[2] += Math.signum(turn) * Math.min(Math.abs(turn), TURN_SPEED * passed);
        if (left < 0.5 && Math.abs(turn) < 2) {
            driving = false;
        }
    }

    private void collect() {
        double[] intake = BallLocator.toField(
                new double[] {BallVisionConfig.INTAKE_REACH, 0}, robot[0], robot[1], robot[2]);
        for (double[] ball : new ArrayList<>(balls)) {
            boolean reached = Math.hypot(ball[0] - intake[0], ball[1] - intake[1]) < INTAKE_CATCHES_WITHIN;
            if (reached && auto.intakeWanted && !stuckBalls.contains(ball)) {
                balls.remove(ball);
                collected.add(ball[0]);
                holding++;
                mostHeld = Math.max(mostHeld, holding);
                seenBalls.collected(intake[0], intake[1], 10);
                log.add("picked up", intake[0], intake[1], "now holding " + holding);
            }
        }
    }

    private void shoot(double passed) {
        sinceShot += passed;
        if (auto.triggerWanted && holding > 0 && sinceShot > SECONDS_PER_SHOT) {
            sinceShot = 0;
            holding--;
            scored++;
        }
    }

    private void takePicture() {
        if (!looking || cameraProblem != null || seconds - lastPicture < SECONDS_PER_PICTURE) {
            return;
        }
        lastPicture = seconds;
        List<double[]> seen = new ArrayList<>();
        StringBuilder detail = new StringBuilder("120 ms");
        for (double[] ball : balls) {
            if (inView(ball[0], ball[1], 1, BallVisionConfig.MAX_RANGE)
                    && BallVisionConfig.isOurs(ball[0], ball[1], RobotConfig.AllianceColor.RED)) {
                double[] spot = {ball[0] + noise.nextDouble() - 0.5, ball[1] + noise.nextDouble() - 0.5};
                seen.add(spot);
                detail.append(String.format(Locale.US, "; %.1f %.1f (%.2f)", spot[0], spot[1], 0.8));
            }
        }
        seenBalls.update(seen, seconds, (x, y) -> inView(x, y, 0.85, 50));
        log.add("seen", robot[0], robot[1], detail.toString());
    }

    private boolean inView(double x, double y, double partOfPicture, double range) {
        double[] fromRobot = BallLocator.fromField(x, y, robot[0], robot[1], robot[2]);
        double[] view = camera.toView(fromRobot, BallVisionConfig.POLLEN_RADIUS);
        return view != null && Math.hypot(fromRobot[0], fromRobot[1]) < range
                && Math.abs(view[0]) < partOfPicture * HALF_VIEW[0]
                && Math.abs(view[1]) < partOfPicture * HALF_VIEW[1];
    }
}
