package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.helperClasses.ResultLog;
import org.firstinspires.ftc.teamcode.robot.helperClasses.Tally;

/**
 * Drives straight out and back again and again, to see how far the robot ends from where it began.
 * Mark the robot's starting spot with tape first. After each run, measure from the tape to the robot
 * and enter it with the D-pad: odometry reports its own error, but it can't see its own drift.
 * A: start, and save a run. D-pad up/down: the tape measurement. B: start the count again.
 */
@TeleOp(name = "Drive Accuracy Test", group = "Tests")
public class DriveAccuracyTest extends OpMode {
    public static double DISTANCE = 48; // inches out, then back. Needs that much clear floor ahead.
    public static double PASS_INCHES = 1;
    public static int RUNS_IN_A_ROW = 10;
    private static final double TAPE_STEP = 0.25;
    private static final double LEG_SECONDS = 8;

    private enum State { WAITING, GOING_OUT, COMING_BACK, MEASURING }

    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose home = poses.of(24, 24, 0); // any spot: only the difference from it matters
    private final Pose away = poses.of(24 + DISTANCE, 24, 0);
    private final ElapsedTime leg = new ElapsedTime();
    private Tally tally = new Tally();
    private Drivetrain drivetrain;
    private ResultLog results;
    private State state = State.WAITING;
    private double odometryInches;
    private double odometryDegrees;
    private double tapeInches;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap);
        drivetrain.follower.setPose(home);
        drivetrain.follower.update();
        results = new ResultLog("drive");
        telemetry.addLine("Mark where the robot sits with tape, then press PLAY");
        telemetry.update();
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        boolean legOver = !drivetrain.follower.isBusy() || leg.seconds() > LEG_SECONDS;
        // Read every loop, so a press while driving isn't acted on later
        boolean aPressed = gamepad1.aWasPressed();
        int steps = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        if (state == State.WAITING && aPressed) {
            driveTo(away, State.GOING_OUT);
        } else if (state == State.GOING_OUT && legOver) {
            driveTo(home, State.COMING_BACK);
        } else if (state == State.COMING_BACK && legOver) {
            finishRun();
        } else if (state == State.MEASURING) {
            enterTapeMeasurement(aPressed, steps);
        }
        if (gamepad1.bWasPressed() && state != State.GOING_OUT && state != State.COMING_BACK) {
            results.add("count restarted", tally.text(RUNS_IN_A_ROW, RUNS_IN_A_ROW));
            state = State.WAITING;
            tapeInches = 0;
            tally = new Tally();
        }
        show();
    }

    @Override
    public void stop() {
        drivetrain.follower.stop();
        results.close();
    }

    private void driveTo(Pose goal, State next) {
        Pose pose = drivetrain.follower.pose();
        drivetrain.follower.follow(path(line(pose, goal).tangent()).linear(pose, goal));
        leg.reset();
        state = next;
    }

    private void finishRun() {
        drivetrain.follower.stop();
        Pose pose = drivetrain.follower.pose();
        odometryInches = Math.hypot(pose.x() - home.x(), pose.y() - home.y());
        odometryDegrees = Math.abs(Math.IEEEremainder(drivetrain.getRobotHeading(), 360));
        tapeInches = 0;
        state = State.MEASURING;
    }

    private void enterTapeMeasurement(boolean aPressed, int steps) {
        tapeInches = Math.max(0, tapeInches + steps * TAPE_STEP);
        if (!aPressed) {
            return;
        }
        tally.add(tapeInches <= PASS_INCHES);
        results.add("run " + tally.attempts(), String.format("tape %.2f in, odometry %.2f in and %.1f deg",
                tapeInches, odometryInches, odometryDegrees));
        driveTo(away, State.GOING_OUT);
    }

    private void show() {
        if (state == State.WAITING) {
            telemetry.addLine("A: drive " + DISTANCE + " in forward and back");
        } else if (state == State.MEASURING) {
            telemetry.addLine("Measure from the tape mark to the robot.");
            telemetry.addData("tape measurement (D-pad up/down)", "%.2f in", tapeInches);
            telemetry.addLine("A: save it and go again");
            telemetry.addData("odometry thinks it is off by", "%.2f in, %.1f deg", odometryInches, odometryDegrees);
        } else {
            telemetry.addLine("driving...");
        }
        telemetry.addData("runs within " + PASS_INCHES + " in by tape", "%d in a row, %d needed%s", tally.streak(),
                RUNS_IN_A_ROW, tally.streak() >= RUNS_IN_A_ROW ? "  PASS MARK MET" : "");
        telemetry.addData("runs so far", tally.attempts());
        telemetry.addData("results", results.getStatus());
        telemetry.update();
    }
}
