package org.firstinspires.ftc.teamcode.tests;

import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;

import java.util.Collections;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * The team's simulator (FTCodeSim) with no viewer, a pretend camera and one pretend ball, for running the
 * ball pickup OpModes in tests. It runs in real time. Its speeds are rough, so tests check what the robot
 * does and where it ends up, not how fast it gets there.
 */
final class PickupSimulation {
    private static final double CAMERA_HALF_VIEW_DEGREES = 24;
    private static final double CAMERA_NEAREST_INCHES = 5; // nearer than this the ball is under the camera
    private static final double CAMERA_FARTHEST_INCHES = 90;
    private static final double COLLECT_INCHES = 2.5; // the intake roller this near the ball has it
    private static final long LOOP_MILLISECONDS = 10;
    private static final long TRACE_NANOSECONDS = 250_000_000L;

    final SimHardwareMap hardwareMap = new SimHardwareMap();
    final V1SimPinpoint pinpoint;
    final Gamepad gamepad = new Gamepad();
    final ElementVision camera;
    private final Map<String, String> shown = new HashMap<>();
    private final Telemetry telemetry = mock(Telemetry.class);
    private final boolean tracing = System.getProperty("simTrace") != null;
    private OpMode opMode;
    private double[] ball; // {x, y} on the field, or null
    private boolean ballSeen;
    private double ballTx;
    private double ballAhead;
    private double pictureSeconds = Double.NaN; // when it was taken, on the System.nanoTime() clock
    boolean cameraIsDead; // no new pictures: the last one stays
    private long lastTrace;
    boolean collected;
    boolean collectedWithIntakeOn;
    double turnedDegrees;

    PickupSimulation() {
        this(new V1SimDrivetrain(drivetrainConfig()), mock(ElementVision.class));
        hardwareMap.register(RobotConfig.LOGITECH, mock(WebcamName.class));

        when(camera.elementDetected()).thenAnswer(call -> ballSeen);
        when(camera.getElementDeltaX()).thenAnswer(call -> ballSeen ? ballTx : Double.NaN);
        when(camera.getElementDistanceInches()).thenAnswer(call -> ballSeen ? ballAhead : Double.NaN);
        when(camera.getPollenSeen()).thenAnswer(call -> ballSeen
                ? Collections.singletonList(new double[] {ballTx, ballAhead}) : Collections.emptyList());
        when(camera.getPictureSeconds()).thenAnswer(call -> pictureSeconds);
        when(camera.getNextPictureSeconds()).thenAnswer(call -> pictureSeconds);
        when(camera.getElementColor()).thenAnswer(call -> ballSeen ? "Yellow" : "None");
    }

    /** With another drivetrain and camera, as those of the whole field in V1SimWorld. */
    PickupSimulation(SimulatedMecanum drivetrain, ElementVision camera) {
        this.camera = camera;
        hardwareMap.register(drivetrain);
        pinpoint = new V1SimPinpoint(drivetrain);
        hardwareMap.register(RobotConfig.PINPOINT, pinpoint);
        doAnswer(call -> {
            shown.put(call.getArgument(0), String.valueOf((Object) call.getArgument(1)));
            return null;
        }).when(telemetry).addData(anyString(), (Object) any());
    }

    /** Presses init and start on the Driver Station. */
    void start(OpMode opMode) {
        this.opMode = opMode;
        opMode.hardwareMap = hardwareMap;
        opMode.gamepad1 = gamepad;
        opMode.gamepad2 = new Gamepad();
        opMode.telemetry = telemetry;
        opMode.init();
        opMode.init_loop();
        opMode.start();
    }

    void putBallAt(double x, double y) {
        ball = new double[] {x, y};
        collected = false;
    }

    /** The last thing the OpMode showed on the Driver Station under this caption. */
    String shown(String caption) {
        return shown.getOrDefault(caption, "");
    }

    Pose pose() {
        return Drivetrain.follower.pose();
    }

    double intakePower() {
        return hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR).getPower();
    }

    void run(double seconds) throws InterruptedException {
        runUntil(() -> false, seconds);
    }

    /** Returns whether it happened before the time ran out. */
    boolean runUntil(BooleanSupplier happened, double timeoutSeconds) throws InterruptedException {
        long end = System.nanoTime() + (long) (timeoutSeconds * 1e9);
        double lastHeading = pose().heading();
        while (System.nanoTime() < end) {
            if (happened.getAsBoolean()) {
                return true;
            }
            lookThroughCamera();
            opMode.loop();
            hardwareMap.update();
            Thread.sleep(LOOP_MILLISECONDS);
            double heading = pose().heading();
            turnedDegrees += Math.abs(PickupGeometry.headingChangeDegrees(lastHeading, heading));
            lastHeading = heading;
            trace();
        }
        return happened.getAsBoolean();
    }

    /** What a camera on the robot would see of the ball, and whether the intake has reached it. */
    private void lookThroughCamera() {
        if (cameraIsDead) {
            return;
        }
        ballSeen = false;
        pictureSeconds = System.nanoTime() / 1e9;
        if (ball == null || collected) {
            return;
        }
        Pose pose = pose();
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double intakeX = pose.x() + PickupGeometry.INTAKE_FORWARD_INCHES * cos;
        double intakeY = pose.y() + PickupGeometry.INTAKE_FORWARD_INCHES * sin;
        if (Math.hypot(ball[0] - intakeX, ball[1] - intakeY) < COLLECT_INCHES) {
            collected = true;
            collectedWithIntakeOn = intakePower() > 0;
            return;
        }
        double fromCameraX = ball[0] - (pose.x() + PickupGeometry.CAMERA_FORWARD_INCHES * cos);
        double fromCameraY = ball[1] - (pose.y() + PickupGeometry.CAMERA_FORWARD_INCHES * sin);
        double distance = Math.hypot(fromCameraX, fromCameraY);
        ballTx = -PickupGeometry.headingChangeDegrees(pose.heading(), Math.atan2(fromCameraY, fromCameraX));
        ballAhead = distance * Math.cos(Math.toRadians(ballTx)); // the real camera gives how far ahead
        ballSeen = Math.abs(ballTx) < CAMERA_HALF_VIEW_DEGREES && distance > CAMERA_NEAREST_INCHES
                && distance < CAMERA_FARTHEST_INCHES;
    }

    /** With -DsimTrace, prints where the robot is four times a second. */
    private void trace() {
        if (!tracing || System.nanoTime() - lastTrace < TRACE_NANOSECONDS) {
            return;
        }
        lastTrace = System.nanoTime();
        Pose pose = pose();
        System.out.printf("TRACE x=%.1f y=%.1f h=%.0f v=%.1f busy=%b seen=%b tx=%.1f ahead=%.1f intake=%.1f | %s | %s | inside=%s%n",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), Drivetrain.follower.velocity().linSpeed(),
                Drivetrain.follower.isBusy(), ballSeen, ballTx, ballAhead, intakePower(), shown("doing"), shown("shooting"), shown("balls inside"));
    }

    /** The same robot the team's SimTest describes, driven by the team's own Pedro numbers. */
    static SimMecanumConfig drivetrainConfig() {
        SimMecanumConfig config = new SimMecanumConfig();
        config.frontLeftMotorName = RobotConfig.FRONT_LEFT_MOTOR_NAME;
        config.frontRightMotorName = RobotConfig.FRONT_RIGHT_MOTOR_NAME;
        config.backLeftMotorName = RobotConfig.BACK_LEFT_MOTOR_NAME;
        config.backRightMotorName = RobotConfig.BACK_RIGHT_MOTOR_NAME;
        config.wheelbase = 16;
        config.trackWidth = 16;
        config.wheelRadius = 1.889765;
        config.staticVelocityRegion = 1;
        config.staticFriction = 0.5;
        config.maxAcceleration = 200;
        config.turnNaturalDeceleration = 2.5;
        config.maxTurnAccel = 10;
        config.maxAngularVelocity = 5;
        config.field = SeasonField.BIOBUZZ;
        config.robotGeometry = new RobotGeometry(16, 16, 0, -2);
        config.robotModel = SourceType.ROBOT_MECANUM_BASE;
        config.foresightConfig = Constants.foresightConfig;
        return config;
    }
}
