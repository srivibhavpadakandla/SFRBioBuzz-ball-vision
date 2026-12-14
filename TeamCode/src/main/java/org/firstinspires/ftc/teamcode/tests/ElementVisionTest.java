package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

/**
 * Shows the nearest ball's angle and distance. Hold A and Pedro drives to it with the intake on.
 * Let go of A, or move a stick, to take over.
 */
@TeleOp(name = "Element Vision Test", group = "Tests")
public class ElementVisionTest extends OpMode {
    private static final double DRIVE_PAST_INCHES = 6; // past the ball, so the intake goes over it
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final RobotHardware robot = new RobotHardware();
    private Drivetrain drivetrain;
    private ElementVision vision;
    private Intake intake;

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap);
        robot.initLogitech(hardwareMap);
        robot.initIntakeTrigger(hardwareMap);
        vision = new ElementVision(robot.logitech);
        intake = new Intake(robot.intakeMotor);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        drivetrain.follower.setPose(poseFactory.of(72, 72, 90));
        vision.beginAutoFind();
    }

    @Override
    public void loop() {
        vision.update();
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);
        boolean driverIsDriving = axial != 0.0 || lateral != 0.0 || yaw != 0.0;

        if (gamepad1.aWasPressed() && vision.elementDetected()) {
            Pose here = drivetrain.follower.pose();
            drivetrain.follower.follow(line(here, elementPose(here)).tangent());
        } else if (!gamepad1.a || driverIsDriving || !drivetrain.follower.following()) {
            drivetrain.drive(axial, lateral, yaw);
        }
        intake.setIntakePower(gamepad1.a ? 1.0 : 0.0);
        drivetrain.follower.update();

        telemetry.addData("ball", vision.elementDetected() ? vision.getElementColor() : "none");
        telemetry.addData("tx (deg, + is right)", vision.getElementDeltaX());
        telemetry.addData("distance (in)", vision.getElementDistanceInches());
        telemetry.addData("driving to it", gamepad1.a && drivetrain.follower.following());
    }

    @Override
    public void stop() {
        vision.close();
    }

    /** Where the ball is on the field, a little past it, from the angle and distance the camera gives. */
    private Pose elementPose(Pose here) {
        double[] spot = spotAhead(here.x(), here.y(), here.heading(), vision.getElementDeltaX(),
                vision.getElementDistanceInches() + DRIVE_PAST_INCHES);
        return poseFactory.of(spot[0], spot[1], Math.toDegrees(spot[2]));
    }

    /** {x, y, heading} of the point this far from the robot, txDegrees to the right of where it faces. */
    static double[] spotAhead(double x, double y, double headingRadians, double txDegrees, double inches) {
        double direction = headingRadians - Math.toRadians(txDegrees); // headings grow to the left
        return new double[] {x + inches * Math.cos(direction), y + inches * Math.sin(direction), direction};
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}
