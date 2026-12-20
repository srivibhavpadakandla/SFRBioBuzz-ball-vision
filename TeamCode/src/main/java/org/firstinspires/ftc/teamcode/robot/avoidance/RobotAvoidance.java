package org.firstinspires.ftc.teamcode.robot.avoidance;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;

import java.util.ArrayList;
import java.util.List;

import bass.config.Configuration;

/**
 * Everything the teleop needs to avoid other robots, behind one class: the sign camera, the map
 * of robots seen, the stick assist and the planner's obstacles.
 *
 * <p>Never throws. With no webcam it stays off, {@link #problem()} says why, and the teleop
 * drives exactly as before.
 */
public class RobotAvoidance {
    private final ObstacleTracker tracker;
    private final PathGuard pathGuard;
    private final DodgeController dodge;
    private SignRobotDetector detector;
    private String problem = "";
    private boolean enabled;
    private int lastSightings;

    public RobotAvoidance(HardwareMap hardwareMap, Configuration plannerConfiguration) {
        pathGuard = new PathGuard(plannerConfiguration);
        tracker = new ObstacleTracker(pathGuard.fieldStructureAreas());
        dodge = new DodgeController(pathGuard.fieldStructureAreas());
        try {
            WebcamName camera = hardwareMap.get(WebcamName.class, RobotConfig.LOGITECH);
            detector = new SignRobotDetector(camera);
            enabled = true;
        } catch (RuntimeException e) {
            problem = "no webcam named '" + RobotConfig.LOGITECH + "' (" + e.getClass().getSimpleName() + ")";
            enabled = false;
        }
    }

    /** Call once per loop with our pose (heading in radians). */
    public void update(double robotX, double robotY, double headingRad, double nowS) {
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
        } catch (RuntimeException e) {
            problem = "camera error: " + e.getMessage();
        }
        tracker.update(points, nowS);
    }

    /** The driver's push after the assist. When off, the push is returned unchanged. */
    public AvoidanceAssist.Result filterDrive(double forward, double left,
                                              double robotX, double robotY, double headingRad) {
        List<double[]> robots = enabled ? tracker.confirmed() : new ArrayList<double[]>();
        return AvoidanceAssist.filter(forward, left, robotX, robotY, headingRad, robots);
    }

    /** Call just before asking Bass for a path, so it plans around the robots seen. */
    public void prepareForPlanning() {
        pathGuard.setRobots(enabled ? tracker.confirmed() : new ArrayList<double[]>());
    }

    public boolean isPathBlocked(double robotX, double robotY, List<double[]> pathPoints) {
        return enabled && PathGuard.isBlocked(robotX, robotY, pathPoints, tracker.confirmed());
    }

    /**
     * For automatic drives: keep going, dodge, re-plan or carry on after a dodge. Always
     * CONTINUE when avoidance is off.
     *
     * @param goalX where the drive is going, or NaN when holding still
     */
    public DodgeController.Action step(double robotX, double robotY, double headingRad, double goalX, double goalY,
                                       List<double[]> pathPoints, double nowS) {
        if (!enabled) {
            return DodgeController.Action.CONTINUE;
        }
        return dodge.step(robotX, robotY, headingRad, goalX, goalY, tracker.confirmed(), pathPoints, nowS);
    }

    /** Where to drive to get out of the way, after {@link #step} returned DODGE. */
    public double[] escapePoint() {
        return dodge.escapePoint();
    }

    public boolean isDodging() {
        return enabled && dodge.isDodging();
    }

    /** Forget any dodge in progress, e.g. when the driver takes over. */
    public void resetDodge() {
        dodge.reset();
    }

    /** Turns the assist on or off. It cannot be turned on without a webcam. */
    public void setEnabled(boolean on) {
        enabled = on && detector != null;
        if (!enabled) {
            pathGuard.setRobots(new ArrayList<double[]>());
            dodge.reset();
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean hasCamera() {
        return detector != null;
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
