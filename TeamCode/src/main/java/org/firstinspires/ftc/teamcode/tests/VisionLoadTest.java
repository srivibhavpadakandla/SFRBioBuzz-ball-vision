package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.avoidance.AvoidanceConfig;
import org.firstinspires.ftc.teamcode.robot.avoidance.BallSighting;
import org.firstinspires.ftc.teamcode.robot.avoidance.RobotSighting;
import org.firstinspires.ftc.teamcode.robot.avoidance.SignRobotDetector;

import java.util.List;

/**
 * Phase 0 bench test: can the Control Hub run the Logitech (balls and robot signs, one feed)
 * and the Limelight (hive AprilTags) together and still loop fast enough to drive?
 *
 * <p>Runs on the full robot or on a bench with only the hub and cameras: whatever is missing is
 * skipped and reported. Put balls and a red or blue sign (at least 6.5 x 2.5 in) in front of the
 * webcam for a realistic load.
 *
 * <p>Gamepad 1: dpad up / down changes the webcam resolution (the feed restarts), A clears the
 * loop-time numbers. PASS needs the 95th percentile loop under {@link #LOOP_LIMIT_MS} and the
 * webcam at {@link #MIN_FPS} or more.
 */
@TeleOp(name = "Vision Load Test", group = "Tests")
public class VisionLoadTest extends OpMode {
    static final double LOOP_LIMIT_MS = 30;
    static final double MIN_FPS = 15;
    private static final int[][] RESOLUTIONS = {{320, 240}, {640, 480}, {800, 600}};

    private SignRobotDetector webcam;
    private Limelight3A limelight;
    private Drivetrain drivetrain;
    private int resolution = 1;
    private String webcamProblem = "";
    private String limelightProblem = "";
    private String drivetrainProblem = "";
    private final LoopStats loops = new LoopStats(300);
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime sinceRestart = new ElapsedTime();

    @Override
    public void init() {
        startWebcam();
        try {
            limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (RuntimeException e) {
            limelightProblem = "not found (" + e.getClass().getSimpleName() + ")";
        }
        try {
            drivetrain = new Drivetrain(hardwareMap);
        } catch (RuntimeException e) {
            drivetrainProblem = "not found (" + e.getClass().getSimpleName() + "): bench mode";
        }
        telemetry.addLine("Vision Load Test ready. Start, then wait 10 s for the numbers to settle.");
        telemetry.update();
    }

    private void startWebcam() {
        if (webcam != null) {
            webcam.close();
            webcam = null;
        }
        AvoidanceConfig.IMAGE_WIDTH_PX = RESOLUTIONS[resolution][0];
        AvoidanceConfig.IMAGE_HEIGHT_PX = RESOLUTIONS[resolution][1];
        try {
            webcam = new SignRobotDetector(hardwareMap.get(WebcamName.class, RobotConfig.LOGITECH));
            webcamProblem = "";
        } catch (RuntimeException e) {
            webcamProblem = "not found (" + e.getClass().getSimpleName() + ")";
        }
        loops.clear();
        sinceRestart.reset();
    }

    @Override
    public void start() {
        loopTimer.reset();
        loops.clear();
    }

    @Override
    public void loop() {
        loops.add(loopTimer.milliseconds());
        loopTimer.reset();

        if (gamepad1.dpadUpWasPressed() && resolution < RESOLUTIONS.length - 1) {
            resolution++;
            startWebcam();
        } else if (gamepad1.dpadDownWasPressed() && resolution > 0) {
            resolution--;
            startWebcam();
        }
        if (gamepad1.aWasPressed()) {
            loops.clear();
        }

        // The same work the teleop does each loop.
        if (drivetrain != null) {
            drivetrain.follower.update();
        }
        List<RobotSighting> signs = null;
        List<BallSighting> balls = null;
        if (webcam != null) {
            signs = webcam.sightings();
            balls = webcam.balls();
        }
        LLResult tags = limelight != null ? limelight.getLatestResult() : null;

        double fps = webcam != null ? webcam.fps() : 0;
        boolean settled = sinceRestart.seconds() > 5 && loops.count() > 100;
        boolean pass = webcam != null && loops.p95() < LOOP_LIMIT_MS && fps >= MIN_FPS;
        telemetry.addData("RESULT", !settled ? "settling..." : pass ? "PASS" : "FAIL");
        telemetry.addData("Webcam resolution", "%d x %d (dpad up/down)", RESOLUTIONS[resolution][0], RESOLUTIONS[resolution][1]);
        telemetry.addData("Loop ms avg / p95 / worst", "%.1f / %.1f / %.1f  (limit %.0f)",
                loops.average(), loops.p95(), loops.worst(), LOOP_LIMIT_MS);
        telemetry.addData("Webcam fps", "%.1f  (need %.0f)", fps, MIN_FPS);
        telemetry.addData("Webcam", webcam == null ? webcamProblem
                : String.format("%d sign(s), %d ball(s) in view", signs.size(), balls.size()));
        if (balls != null && !balls.isEmpty()) {
            BallSighting b = balls.get(0);
            telemetry.addData("First ball", "%s, %.0f in, %.0f deg left",
                    b.nectar ? "NECTAR" : "POLLEN", b.where.rangeIn, Math.toDegrees(b.where.bearingRad));
        }
        telemetry.addData("Limelight", limelight == null ? limelightProblem
                : tags == null || !tags.isValid() ? "running, no tags in view"
                : String.format("%d tag(s), %.0f ms latency", tags.getFiducialResults().size(),
                        tags.getStaleness() + tags.getCaptureLatency() + tags.getTargetingLatency()));
        telemetry.addData("Drivetrain", drivetrain == null ? drivetrainProblem : "odometry updating");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (webcam != null) {
            webcam.close();
        }
        if (limelight != null) {
            limelight.stop();
        }
        AvoidanceConfig.IMAGE_WIDTH_PX = 640;
        AvoidanceConfig.IMAGE_HEIGHT_PX = 480;
    }
}
