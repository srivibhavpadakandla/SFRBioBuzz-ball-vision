package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.robot.BallVision;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BeamCheck;

import java.util.ArrayList;
import java.util.List;

/**
 * Run before each match: press INIT and read the list. Nothing moves, and PLAY isn't needed.
 * Each line says PASS or FAIL. The beam breaks pass once a ball has been put through each.
 * A part that's missing from the robot's configuration shows as FAIL instead of stopping the check.
 */
@TeleOp(name = "Pre-Match Check", group = "Tests")
public class PreMatchCheck extends OpMode {
    public static double MIN_BATTERY_VOLTS = 12.5;

    private final RobotHardware robot = new RobotHardware();
    private final BeamCheck queueBeam = new BeamCheck();
    private final BeamCheck exitBeam = new BeamCheck();
    private final List<String> lines = new ArrayList<>();
    private BallVision ballVision;
    private String odometryProblem;
    private String limelightProblem;
    private String beamProblem;
    private int failures;

    @Override
    public void init() {
        odometryProblem = setUp(() -> robot.initDrivetrain(hardwareMap));
        beamProblem = setUp(() -> robot.initStorageBeams(hardwareMap));
        limelightProblem = setUp(() -> {
            robot.initLimelight(hardwareMap);
            robot.limelight.start();
        });
        ballVision = new BallVision(hardwareMap, "check"); // reports its own problems
        ballVision.look();
    }

    @Override
    public void init_loop() {
        check();
    }

    @Override
    public void loop() {
        check();
    }

    @Override
    public void stop() {
        ballVision.close();
        if (limelightProblem == null) {
            robot.limelight.stop();
        }
    }

    /** @return why the part couldn't be set up, or null if it could */
    private static String setUp(Runnable part) {
        try {
            part.run();
            return null;
        } catch (RuntimeException e) {
            return "not found: " + e.getMessage();
        }
    }

    private void check() {
        lines.clear();
        failures = 0;
        checkBattery();
        checkOdometry();
        checkLimelight();
        checkWebcam();
        checkBeam("queue beam break", queueBeam, beamProblem == null ? robot.intakeQueueBeam : null);
        checkBeam("exit beam break", exitBeam, beamProblem == null ? robot.exitPollenBeam : null);

        telemetry.addLine(failures == 0 ? "READY" : "NOT READY: " + failures + " to fix");
        for (String line : lines) {
            telemetry.addLine(line);
        }
        telemetry.update();
    }

    private void add(String name, boolean passed, String detail) {
        failures += passed ? 0 : 1;
        lines.add((passed ? "PASS  " : "FAIL  ") + name + ": " + detail);
    }

    private void checkBattery() {
        if (!hardwareMap.voltageSensor.iterator().hasNext()) {
            add("battery", false, "no voltage sensor");
            return;
        }
        double volts = hardwareMap.voltageSensor.iterator().next().getVoltage();
        add("battery", volts >= MIN_BATTERY_VOLTS, String.format("%.2f V (needs %.1f)", volts, MIN_BATTERY_VOLTS));
    }

    private void checkOdometry() {
        if (odometryProblem != null) {
            add("odometry", false, odometryProblem);
            return;
        }
        robot.pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = robot.pinpoint.getDeviceStatus();
        add("odometry", status == GoBildaPinpointDriver.DeviceStatus.READY, "Pinpoint " + status);
    }

    private void checkLimelight() {
        if (limelightProblem != null) {
            add("Limelight", false, limelightProblem);
            return;
        }
        LLResult result = robot.limelight.getLatestResult();
        boolean answering = robot.limelight.isConnected() && result != null;
        add("Limelight", answering, !answering ? "not answering: check its USB cable and that it has started up"
                : result.isValid() ? "connected, sees a tag" : "connected, no tag in view");
    }

    private void checkWebcam() {
        ballVision.update(0, 0, 0, 0, 0, null);
        String problem = ballVision.getProblem();
        boolean hasPicture = ballVision.latestFrame() != null;
        add("webcam and ball model", problem == null && hasPicture,
                problem != null ? problem : hasPicture ? "pictures coming in" : "no picture yet");
    }

    private void checkBeam(String name, BeamCheck check, DigitalChannel beam) {
        if (beam == null) {
            add(name, false, beamProblem);
            return;
        }
        check.update(!beam.getState()); // the beam reads false while a ball blocks it
        add(name, check.isChecked(), check.text());
    }
}
