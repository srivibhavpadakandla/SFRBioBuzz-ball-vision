package org.firstinspires.ftc.teamcode.robot.avoidance;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;

import java.util.ArrayList;
import java.util.List;

import bass.config.Configuration;

/**
 * Everything auto and teleop need to avoid other robots, behind one class: the sign camera, the
 * map of robots seen, crash detection, dodging and the planner's obstacles.
 *
 * <p>Never throws. With no webcam it stays off, {@link #problem()} says why, and the teleop
 * drives exactly as before (crash detection still works).
 */
public class RobotAvoidance {
    private final ObstacleTracker tracker;
    private final PathGuard pathGuard;
    private final DodgeController dodge;
    private SignRobotDetector detector;
    private String problem = "";
    private boolean enabled;
    private int lastSightings;
    /** Balls in the latest frame, in our own frame: {forward, left, isNectar 0/1}. */
    private List<double[]> lastBalls = new ArrayList<>();
    private final CrashDetector crash = new CrashDetector();
    /** Where we hit something: {x, y, 0, 0, forgetAtS}. Avoided like a robot standing still. */
    private final List<double[]> crashMarks = new ArrayList<>();
    private double lastNowS;
    private int crashCount;
    private String lastCrash = "none";

    public RobotAvoidance(HardwareMap hardwareMap, Configuration plannerConfiguration) {
        pathGuard = new PathGuard(plannerConfiguration);
        tracker = new ObstacleTracker(pathGuard.fieldStructureAreas());
        dodge = new DodgeController(pathGuard.fieldStructureAreas());
        try {
            WebcamName camera = hardwareMap.get(WebcamName.class, RobotConfig.LOGITECH);
            detector = new SignRobotDetector(camera);
            enabled = AvoidanceConfig.CAMERA_AVOIDANCE_ON;
        } catch (RuntimeException e) {
            problem = "no webcam named '" + RobotConfig.LOGITECH + "' (" + e.getClass().getSimpleName() + ")";
            enabled = false;
        }
    }

    /** Call once per loop with our pose (heading in radians). */
    public void update(double robotX, double robotY, double headingRad, double nowS) {
        lastNowS = nowS;
        if (detector == null) {
            return;
        }
        List<double[]> points = new ArrayList<>();
        try {
            List<RobotSighting> seen = detector.sightings();
            lastSightings = seen.size();
            double yaw = Math.toRadians(AvoidanceConfig.CAMERA_YAW_DEG);
            for (RobotSighting s : seen) {
                points.add(s.toField(robotX, robotY, headingRad,
                        AvoidanceConfig.CAMERA_FORWARD_IN, AvoidanceConfig.CAMERA_LEFT_IN, yaw));
            }
            List<double[]> balls = new ArrayList<>();
            for (BallSighting b : detector.balls()) {
                // Our own frame is the field frame with us at the origin facing +x.
                double[] p = b.where.toField(0, 0, 0,
                        AvoidanceConfig.CAMERA_FORWARD_IN, AvoidanceConfig.CAMERA_LEFT_IN, yaw);
                balls.add(new double[] {p[0], p[1], b.nectar ? 1 : 0, b.nectar && b.blue ? 1 : 0});
            }
            lastBalls = balls;
        } catch (RuntimeException e) {
            problem = "camera error: " + e.getMessage();
            lastBalls = new ArrayList<>(); // never chase balls from an old frame
        }
        tracker.update(points, nowS);
    }

    /** Call just before asking Bass for a path, so it plans around the robots seen. */
    public void prepareForPlanning() {
        pathGuard.setRobots(obstacles());
    }

    public boolean isPathBlocked(double robotX, double robotY, List<double[]> pathPoints) {
        return PathGuard.isBlocked(robotX, robotY, pathPoints, obstacles());
    }

    /** Robots the camera sees (when on), plus places we recently crashed into. */
    private List<double[]> obstacles() {
        List<double[]> all = new ArrayList<>(enabled ? tracker.confirmed() : new ArrayList<double[]>());
        for (int i = crashMarks.size() - 1; i >= 0; i--) {
            if (crashMarks.get(i)[4] <= lastNowS) {
                crashMarks.remove(i);
            }
        }
        for (double[] m : crashMarks) {
            all.add(new double[] {m[0], m[1], 0, 0});
        }
        return all;
    }

    /**
     * For automatic drives: keep going, dodge, back off after a crash, re-plan, or carry on after
     * a dodge. Crash detection works even with the camera off.
     *
     * @param goalX where the drive is going, or NaN when holding still
     * @param driving true while the drive is meant to be moving us (the follower is busy)
     */
    public DodgeController.Action step(double robotX, double robotY, double headingRad, double goalX, double goalY,
                                       List<double[]> pathPoints, boolean driving, double nowS) {
        lastNowS = nowS;
        boolean watchForCrash = AvoidanceConfig.CRASH_DETECTION_ON && driving && !dodge.isDodging();
        CrashDetector.Crash hit = crash.update(robotX, robotY, headingRad, goalX, goalY, watchForCrash, nowS);
        if (hit != null) {
            return onCrash(hit, robotX, robotY, headingRad, nowS);
        }
        List<double[]> robots = obstacles();
        if (!enabled && !dodge.isDodging() && crashMarks.isEmpty()) {
            return DodgeController.Action.CONTINUE;
        }
        return dodge.step(robotX, robotY, headingRad, goalX, goalY, robots, pathPoints, nowS);
    }

    private DodgeController.Action onCrash(CrashDetector.Crash hit, double x, double y, double headingRad, double nowS) {
        crashCount++;
        lastCrash = String.format("%s at (%.0f, %.0f), %.1f s", hit.kind, x, y, nowS);
        // Mark what we hit just past our edge, the size of a robot, so the planner goes around it.
        double reach = AvoidanceConfig.ourExtentIn(Math.atan2(hit.dirY, hit.dirX) - headingRad)
                + AvoidanceConfig.OTHER_RADIUS_IN;
        crashMarks.add(new double[] {x + hit.dirX * reach, y + hit.dirY * reach, 0, 0,
                nowS + AvoidanceConfig.CRASH_REMEMBER_S});
        if (dodge.startBackOff(x, y, headingRad, hit.dirX, hit.dirY, nowS)) {
            return DodgeController.Action.DODGE;
        }
        return DodgeController.Action.REPLAN;
    }

    /** How many crashes this run, and the last one, for telemetry. */
    public int crashCount() {
        return crashCount;
    }

    public String lastCrash() {
        return lastCrash;
    }

    /** Where to drive to get out of the way, after {@link #step} returned DODGE. */
    public double[] escapePoint() {
        return dodge.escapePoint();
    }

    public boolean isDodging() {
        return dodge.isDodging();
    }

    /** Forget any dodge in progress, e.g. when the driver takes over. */
    public void resetDodge() {
        dodge.reset();
        crash.reset();
    }

    /** Turns the assist on or off. It cannot be turned on without a webcam. */
    public void setEnabled(boolean on) {
        enabled = on && detector != null;
        if (!enabled) {
            pathGuard.setRobots(obstacles());
            dodge.reset();
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean hasCamera() {
        return detector != null;
    }

    /** Balls the webcam saw in its latest frame, relative to us: {forward, left, isNectar, isBlue}. */
    public List<double[]> balls() {
        return lastBalls;
    }

    /**
     * The balls an alliance may pick up: POLLEN and its own NECTAR. The other alliance's NECTAR is
     * left out, since a robot may not control it (game manual G408).
     */
    public List<double[]> ballsFor(boolean blue) {
        List<double[]> out = new ArrayList<>();
        for (double[] b : lastBalls) {
            boolean theirs = b[2] > 0 && (b[3] > 0) != blue;
            if (!theirs) {
                out.add(new double[] {b[0], b[1], b[2]});
            }
        }
        return out;
    }

    public List<double[]> robots() {
        return tracker.confirmed();
    }

    public int lastFrameSightings() {
        return lastSightings;
    }

    public String problem() {
        return problem;
    }

    public void close() {
        if (detector != null) {
            detector.close();
            detector = null;
        }
        enabled = false;
    }
}
