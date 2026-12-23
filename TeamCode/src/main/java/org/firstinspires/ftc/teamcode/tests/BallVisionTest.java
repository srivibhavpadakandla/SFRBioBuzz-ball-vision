package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.BallVision;
import org.firstinspires.ftc.teamcode.robot.BallVisionConfig;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallDetector;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallLocator;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;

/**
 * Shows what the ball detector sees, where it thinks the balls are, and how fast it runs.
 * Nothing moves, and the robot has to stay still: positions are measured from where it sits.
 * A saves a photo for training. Hold B to save one every half second.
 * Y saves how far off it sees a ball that sits at CHECK_BALL_FORWARD / CHECK_BALL_LEFT in BallVisionConfig.
 * X works out the camera's tilt. First put one ball at the spot set in BallVisionConfig.
 * D-pad up/down: exposure. D-pad right/left: gain. Bumpers: white balance.
 */
@TeleOp(name = "Ball Vision Test", group = "Tests")
public class BallVisionTest extends LinearOpMode {
    private static final double SECONDS_BETWEEN_PHOTOS = 0.5;
    private static final int TILT_PICTURES = 15;
    private static final double TILT_SECONDS = 5;
    private static final double POSITION_PASS_INCHES = 2;

    private final ElapsedTime tiltTimer = new ElapsedTime();
    private BallVision ballVision;
    private long lastFrame = 0;
    private int frames = 0;
    private boolean findingTilt = false;
    private int tiltPictures;
    private double sumRight;
    private double sumUp;
    private String tilt;

    @Override
    public void runOpMode() {
        ballVision = new BallVision(hardwareMap, "test");
        ballVision.look();
        tilt = String.format("put one ball %.0f in ahead of the robot's centre and %.0f in left, then press X",
                BallVisionConfig.CALIBRATION_BALL_FORWARD, BallVisionConfig.CALIBRATION_BALL_LEFT);

        ElapsedTime sincePhoto = new ElapsedTime();
        ElapsedTime running = new ElapsedTime();
        int photos = 0;
        while (!isStopRequested()) {
            boolean repeat = gamepad1.b && sincePhoto.seconds() > SECONDS_BETWEEN_PHOTOS;
            if (gamepad1.aWasPressed() || repeat) {
                ballVision.savePhoto("train_" + System.currentTimeMillis());
                sincePhoto.reset();
                photos++;
            }
            changeSettings();
            if (gamepad1.xWasPressed()) {
                startFindingTilt();
            }
            boolean newPicture = notePicture();
            if (findingTilt && newPicture) {
                addTiltPicture();
            }
            // The same call the autos make, with the robot sitting at 0, 0 and facing along x
            ballVision.update(0, 0, 0, 0, 0, null);

            telemetry.addData("status", ballVision.getStatus());
            telemetry.addData("camera settings", ballVision.getCameraStatus());
            telemetry.addData("exposure / gain / white balance", "%d ms / %d / %d K",
                    BallVisionConfig.EXPOSURE_MS, BallVisionConfig.GAIN, BallVisionConfig.WHITE_BALANCE);
            telemetry.addData("photos saved", photos);
            telemetry.addData("tilt", tilt);
            showPicture(running.seconds());
            showPositionError(gamepad1.yWasPressed());
            showRemembered();
            telemetry.update();
            sleep(20);
        }
        ballVision.close();
    }

    private void changeSettings() {
        int exposure = step(gamepad1.dpadUpWasPressed(), gamepad1.dpadDownWasPressed());
        int gain = 10 * step(gamepad1.dpadRightWasPressed(), gamepad1.dpadLeftWasPressed());
        int white = 100 * step(gamepad1.rightBumperWasPressed(), gamepad1.leftBumperWasPressed());
        if (exposure == 0 && gain == 0 && white == 0) {
            return;
        }
        BallVisionConfig.EXPOSURE_MS = Math.max(1, BallVisionConfig.EXPOSURE_MS + exposure);
        BallVisionConfig.GAIN = Math.max(0, BallVisionConfig.GAIN + gain);
        BallVisionConfig.WHITE_BALANCE = Math.max(0, BallVisionConfig.WHITE_BALANCE + white);
        ballVision.changeCameraSettings();
    }

    private static int step(boolean up, boolean down) {
        return (up ? 1 : 0) - (down ? 1 : 0);
    }

    /** @return true once for each new picture */
    private boolean notePicture() {
        BallDetector.Frame frame = ballVision.latestFrame();
        if (frame == null || frame.takenAt == lastFrame) {
            return false;
        }
        lastFrame = frame.takenAt;
        frames++;
        return true;
    }

    private void startFindingTilt() {
        findingTilt = true;
        tiltPictures = 0;
        sumRight = 0;
        sumUp = 0;
        tiltTimer.reset();
        tilt = "measuring...";
    }

    private void addTiltPicture() {
        BallDetector.Detection ball = ballVision.bestPollen();
        if (ball != null) {
            sumRight += ball.right;
            sumUp += ball.up;
            tiltPictures++;
        }
        if (tiltPictures < TILT_PICTURES && tiltTimer.seconds() < TILT_SECONDS) {
            return;
        }
        findingTilt = false;
        double[] aim = tiltPictures < TILT_PICTURES ? null : BallLocator.solveAim(
                sumRight / tiltPictures, sumUp / tiltPictures, BallVisionConfig.CAMERA_HEIGHT,
                BallVisionConfig.CAMERA_FORWARD, BallVisionConfig.CAMERA_LEFT,
                BallVisionConfig.CALIBRATION_BALL_FORWARD, BallVisionConfig.CALIBRATION_BALL_LEFT,
                BallVisionConfig.POLLEN_RADIUS);
        if (aim == null) {
            tilt = tiltPictures < TILT_PICTURES ? "couldn't see the ball steadily, press X to try again"
                    : "set CAMERA_HEIGHT, CAMERA_FORWARD and CAMERA_LEFT first, and check where the ball is";
            return;
        }
        BallVisionConfig.CAMERA_PITCH_UP = aim[0];
        BallVisionConfig.CAMERA_YAW_LEFT = aim[1];
        ballVision.forgetBalls(); // starts using the new numbers
        tilt = String.format("CAMERA_PITCH_UP = %.1f, CAMERA_YAW_LEFT = %.1f. In use now, but copy them into"
                + " BallVisionConfig or they're lost when the robot restarts.", aim[0], aim[1]);
    }

    private void showPicture(double secondsRunning) {
        BallDetector.Frame frame = ballVision.latestFrame();
        if (frame == null) {
            telemetry.addLine("no picture yet");
            return;
        }
        telemetry.addData("model time", "%.0f ms (%.1f pictures per second)",
                frame.processingMs, frames / secondsRunning);
        telemetry.addData("picture delay", "%.0f ms%s", frame.delayMs,
                ballVision.usesCameraClock() ? "" : " (the camera's clock can't be used, so this is a guess)");
        for (BallDetector.Detection seen : frame.detections) {
            double[] spot = ballVision.locate(seen);
            telemetry.addLine(String.format("%s %.2f  %s", seen.label, seen.confidence,
                    spot == null ? "no position"
                            : String.format("%.1f in ahead, %.1f in left, size check %.2f (1 is perfect)",
                            spot[0], spot[1], ballVision.sizeAgreement(seen))));
        }
    }

    /** How far the best ball is seen from the tape-measured spot it was put on. */
    private void showPositionError(boolean save) {
        BallDetector.Detection ball = ballVision.bestPollen();
        double[] spot = ball == null ? null : ballVision.locate(ball);
        if (spot == null) {
            telemetry.addData("position check", "no ball seen");
            return;
        }
        double error = Math.hypot(spot[0] - BallVisionConfig.CHECK_BALL_FORWARD, spot[1] - BallVisionConfig.CHECK_BALL_LEFT);
        String result = String.format("%.1f in off the spot %.0f in ahead, %.0f in left: %s", error,
                BallVisionConfig.CHECK_BALL_FORWARD, BallVisionConfig.CHECK_BALL_LEFT,
                error <= POSITION_PASS_INCHES ? "PASS" : "FAIL");
        telemetry.addData("position check (Y saves it)", result);
        if (save) {
            ballVision.note("position check", spot[0], spot[1], result, true);
        }
    }

    private void showRemembered() {
        telemetry.addData("balls the auto would go for", ballVision.balls().size());
        for (BallMap.Ball ball : ballVision.balls()) {
            telemetry.addLine(String.format("   %.1f in ahead, %.1f in left", ball.x, ball.y));
        }
    }
}
