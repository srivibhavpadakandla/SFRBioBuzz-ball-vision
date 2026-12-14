package org.firstinspires.ftc.teamcode.robot;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallDetector;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallLocator;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.robot.helperClasses.CameraLock;
import org.firstinspires.ftc.teamcode.robot.helperClasses.PoseHistory;
import org.firstinspires.ftc.teamcode.robot.helperClasses.RunLog;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Finds POLLEN with the front webcam and remembers where it is on the field.
 * The Limelight can't do this: on the turret it points 63 degrees up, at the hive.
 * If the camera or the model fails, nothing here throws: getProblem() says why and no balls are reported.
 */
public class BallVision {
    private static final Size PICTURE = new Size(640, 480); // the SDK has C270 and C920 calibration at this size
    private static final double STALE_SECONDS = 1.0;
    private static final double SURELY_SEEN_RANGE = 0.7; // part of MAX_RANGE where the model rarely misses
    private static final double INTAKE_RADIUS = 10;

    private final String runName;
    private final RunLog log;
    private BallDetector detector;
    private VisionPortal portal;
    private CameraLock cameraLock;
    private String setupProblem;

    private final PoseHistory poses = new PoseHistory(2);
    private BallMap map;
    private BallLocator locator;
    private boolean looking = false;
    private long startedAt;
    private long lastFrame;
    private int lastStorageCount;
    private int photos = 0;

    public BallVision(HardwareMap hardwareMap, String opModeName) {
        runName = opModeName + "_" + System.currentTimeMillis();
        log = new RunLog(BallVisionConfig.SAVE_LOGS
                ? new File(AppUtil.FIRST_FOLDER, "ballvision/" + runName + ".csv") : null);
        forgetBalls();
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, RobotConfig.LOGITECH);
            if (!webcam.isAttached()) {
                throw new IllegalStateException("the webcam is not plugged in");
            }
            detector = new BallDetector(BallVisionConfig.MODEL_FOLDER);
            portal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(PICTURE)
                    .addProcessor(detector)
                    .build();
            portal.setProcessorEnabled(detector, false);
            cameraLock = new CameraLock(portal);
        } catch (RuntimeException | LinkageError e) { // LinkageError: the model library didn't load
            setupProblem = e.toString();
            close();
        }
    }

    /** Call every loop, also before start, so the camera settings are in place in time. */
    public void prepareCamera() {
        if (setupProblem == null && BallVisionConfig.LOCK_CAMERA) {
            cameraLock.update(BallVisionConfig.EXPOSURE_MS, BallVisionConfig.GAIN, BallVisionConfig.WHITE_BALANCE);
        }
    }

    public void changeCameraSettings() {
        if (setupProblem == null) {
            cameraLock.restart();
        }
    }

    /** Starts the model. Balls found earlier are kept. Pause it when not looking: it uses a lot of processor time. */
    public void look() {
        if (setupProblem != null || looking) {
            return;
        }
        looking = true;
        startedAt = System.nanoTime();
        detector.setCropTop(BallVisionConfig.CROP_TOP);
        portal.setProcessorEnabled(detector, true);
    }

    public boolean isLooking() {
        return looking;
    }

    public void pause() {
        if (looking) {
            looking = false;
            portal.setProcessorEnabled(detector, false);
        }
    }

    public void forgetBalls() {
        map = new BallMap(BallVisionConfig.SAME_BALL_RADIUS, BallVisionConfig.PICTURES_TO_CONFIRM,
                BallVisionConfig.PICTURES_TO_DROP, BallVisionConfig.REMEMBER_SECONDS);
        locator = new BallLocator(BallVisionConfig.CAMERA_HEIGHT, BallVisionConfig.CAMERA_PITCH_UP,
                BallVisionConfig.CAMERA_FORWARD, BallVisionConfig.CAMERA_LEFT, BallVisionConfig.CAMERA_YAW_LEFT);
    }

    /**
     * Call every loop, right after the robot's position updates.
     * @param turnRate     rad/s
     * @param storageCount balls in the robot, used to notice pickups
     * @param onlySide     alliance whose half of the field to stay on, or null for the whole field
     */
    public void update(double x, double y, double headingDegrees, double turnRate, int storageCount,
                       RobotConfig.AllianceColor onlySide) {
        prepareCamera();
        long now = System.nanoTime();
        poses.add(now, x, y, headingDegrees);
        notePickups(x, y, headingDegrees, storageCount);

        BallDetector.Frame frame = looking ? detector.latest() : null;
        if (frame == null || frame.takenAt == lastFrame || frame.takenAt < startedAt
                || Math.abs(turnRate) > BallVisionConfig.MAX_TURN_RATE || getProblem() != null) {
            return; // the same picture must not count as a second sighting
        }
        lastFrame = frame.takenAt;
        double[] pose = poses.at(frame.takenAt);
        if (pose != null) {
            addSightings(frame, pose, onlySide);
        }
    }

    /** How long to look one way before deciding nothing is there, based on how fast the model runs here. */
    public double secondsPerLook() {
        BallDetector.Frame frame = latestFrame();
        double needed = frame == null ? 0
                : (BallVisionConfig.PICTURES_TO_CONFIRM + 2) * frame.processingMs / 1000;
        return Math.min(BallVisionConfig.MAX_LOOK_SECONDS, Math.max(BallVisionConfig.LOOK_SECONDS, needed));
    }

    private void addSightings(BallDetector.Frame frame, double[] pose, RobotConfig.AllianceColor onlySide) {
        List<double[]> seen = new ArrayList<>();
        StringBuilder detail = new StringBuilder(String.format(Locale.US, "%.0f ms", frame.processingMs));
        for (BallDetector.Detection ball : frame.detections) {
            double[] fromRobot = isPollen(ball) && sizeAgrees(ball) ? locate(ball) : null;
            if (fromRobot == null || Math.hypot(fromRobot[0], fromRobot[1]) > BallVisionConfig.MAX_RANGE) {
                continue;
            }
            double[] spot = BallLocator.toField(fromRobot, pose[0], pose[1], pose[2]);
            if (onlySide == null || BallVisionConfig.isOurs(spot[0], spot[1], onlySide)) {
                seen.add(spot);
                detail.append(String.format(Locale.US, "; %.1f %.1f (%.2f)", spot[0], spot[1], ball.confidence));
            }
        }
        map.update(seen, frame.takenAt / 1e9, (ballX, ballY) -> shouldSee(ballX, ballY, pose));
        log.add("seen", pose[0], pose[1], detail.toString());
    }

    /** Only POLLEN counts, never opponent NECTAR (G408). */
    private static boolean isPollen(BallDetector.Detection seen) {
        return BallVisionConfig.POLLEN_LABEL.equalsIgnoreCase(seen.label)
                && seen.confidence >= BallVisionConfig.MIN_CONFIDENCE;
    }

    /** The distance its size suggests, divided by the distance its place in the picture suggests. */
    public double sizeAgreement(BallDetector.Detection seen) {
        return BallLocator.sizeDepth(seen.size, BallVisionConfig.POLLEN_RADIUS)
                / locator.floorDepth(seen.right, seen.up, BallVisionConfig.POLLEN_RADIUS);
    }

    private boolean sizeAgrees(BallDetector.Detection seen) {
        double most = BallVisionConfig.SIZE_CHECK;
        double ratio = sizeAgreement(seen);
        return most <= 1 || (ratio > 1 / most && ratio < most);
    }

    /** The most confident POLLEN in the latest picture, or null. */
    public BallDetector.Detection bestPollen() {
        BallDetector.Frame frame = latestFrame();
        BallDetector.Detection best = null;
        for (BallDetector.Detection seen : frame == null
                ? Collections.<BallDetector.Detection>emptyList() : frame.detections) {
            if (isPollen(seen) && (best == null || seen.confidence > best.confidence)) {
                best = seen;
            }
        }
        return best;
    }

    public boolean usesCameraClock() {
        return detector != null && detector.usesCameraClock();
    }

    private boolean shouldSee(double ballX, double ballY, double[] pose) {
        double[] fromRobot = BallLocator.fromField(ballX, ballY, pose[0], pose[1], pose[2]);
        return Math.hypot(fromRobot[0], fromRobot[1]) < SURELY_SEEN_RANGE * BallVisionConfig.MAX_RANGE
                && detector.canSee(locator.toView(fromRobot, BallVisionConfig.POLLEN_RADIUS));
    }

    private void notePickups(double x, double y, double headingDegrees, int storageCount) {
        for (int i = lastStorageCount; i < storageCount; i++) {
            double[] intake = BallLocator.toField(
                    new double[] {BallVisionConfig.INTAKE_REACH, 0}, x, y, headingDegrees);
            map.collected(intake[0], intake[1], INTAKE_RADIUS);
            if (looking) {
                log.add("picked up", intake[0], intake[1], "now holding " + (i + 1));
            }
        }
        lastStorageCount = storageCount;
    }

    /** Every ball worth driving to, including ones seen earlier that are out of view now. */
    public List<BallMap.Ball> balls() {
        return getProblem() == null ? map.balls() : Collections.<BallMap.Ball>emptyList();
    }

    /** @return where this ball is now, or null if it was collected or isn't there any more */
    public BallMap.Ball find(int id) {
        return map.get(id);
    }

    public void skip(BallMap.Ball ball) {
        map.skip(ball);
    }

    /** Why balls can't be found right now, or null if everything works. */
    public String getProblem() {
        if (setupProblem != null) {
            return setupProblem;
        }
        if (!BallVisionConfig.cameraMeasured()) {
            return "camera position not set in BallVisionConfig";
        }
        if (detector.getFailure() != null) {
            return detector.getFailure();
        }
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return "camera " + portal.getCameraState();
        }
        if (!detector.isCalibrated()) {
            return "no lens calibration for this webcam: use a Logitech C270 or C920";
        }
        BallDetector.Frame frame = detector.latest();
        long newest = frame == null ? startedAt : Math.max(startedAt, frame.takenAt);
        return looking && System.nanoTime() - newest > STALE_SECONDS * 1e9 ? "no new pictures from the camera" : null;
    }

    public String getStatus() {
        String problem = getProblem();
        String state = problem != null ? problem
                : (looking ? "looking" : "paused") + ", balls known: " + map.balls().size();
        return log.getProblem() == null ? state : state + " (" + log.getProblem() + ")";
    }

    /** Camera settings state, for "Ball Vision Test". */
    public String getCameraStatus() {
        return setupProblem == null ? cameraLock.getStatus() : setupProblem;
    }

    /** Everything the model sees right now, all classes, or null before the first picture. */
    public BallDetector.Frame latestFrame() {
        return detector == null ? null : detector.latest();
    }

    /** @return {forward, left} from the robot's centre, or null if the camera isn't measured */
    public double[] locate(BallDetector.Detection seen) {
        return locator.toRobot(seen.right, seen.up, BallVisionConfig.POLLEN_RADIUS);
    }

    /** Writes one line in this run's log. With a photo, that picture can be used for training later. */
    public void note(String event, double x, double y, String detail, boolean withPhoto) {
        boolean photo = withPhoto && BallVisionConfig.SAVE_LOGS && photos < BallVisionConfig.MAX_PHOTOS_PER_RUN
                && portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
        if (photo) {
            photos++;
            savePhoto(runName + "_" + photos);
        }
        log.add(event, x, y, photo ? detail + " [photo " + photos + "]" : detail);
    }

    /** Saves the next picture, without boxes, to the Control Hub's storage for training. */
    public void savePhoto(String name) {
        if (portal != null) {
            portal.saveNextFrameRaw(name);
        }
    }

    public void close() {
        looking = false;
        if (portal != null) {
            portal.close();
            portal = null;
        }
        if (detector != null) {
            detector.close();
            detector = null;
        }
        if (setupProblem == null) {
            setupProblem = "closed";
        }
        log.close();
    }
}
