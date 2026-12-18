package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

/**
 * Shows the nearest ball's angle and distance, from init on. After start, hold A and Pedro drives to it
 * with the intake on. Let go of A, or move a stick, to take over.
 * Needs the drive motors, the Pinpoint and the "logitech" webcam. The intake motor is optional.
 */
@TeleOp(name = "Element Vision Test", group = "Tests")
public class ElementVisionTest extends OpMode {
    private static final double DRIVE_PAST_INCHES = 6; // past the ball, so the intake goes over it
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final RobotHardware robot = new RobotHardware();
    private final Drivetrain drivetrain = new Drivetrain(robot);
    private ElementVision vision;
    private DcMotor intakeMotor;

    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        drivetrain.init(hardwareMap);
        vision = new ElementVision(hardwareMap);
        intakeMotor = hardwareMap.tryGet(DcMotor.class, RobotConfig.INTAKE_MOTOR); // may not be there
        vision.beginAutoFind(); // on from init, so Camera Stream on the Driver Station shows the boxes
    }

    @Override
    public void init_loop() {
        vision.update();
        showBall();
    }

    @Override
    public void start() {
        drivetrain.follower.setPose(poseFactory.of(72, 72, 90));
    }

    @Override
    public void loop() {
        Follower follower = drivetrain.follower;
        vision.update();
        follower.update();
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);
        boolean driverIsDriving = axial != 0.0 || lateral != 0.0 || yaw != 0.0;

        if (follower.isBusy() && (!gamepad1.a || driverIsDriving)) {
            follower.stop();
        }
        if (gamepad1.aWasPressed() && vision.elementDetected() && !driverIsDriving) {
            Pose here = follower.pose();
            Pose ball = elementPose(here);
            follower.follow(Paths.line(here, ball).linear(here, ball));
        } else if (!follower.isBusy()) {
            drivetrain.drive(axial, lateral, yaw);
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(gamepad1.a ? 1.0 : 0.0);
        }

        showBall();
        telemetry.addData("driving to it", follower.isBusy());
    }

    @Override
    public void stop() {
        vision.close();
    }

    private void showBall() {
        telemetry.addData("ball", vision.elementDetected() ? vision.getElementColor() : "none");
        telemetry.addData("tx (deg, + is right)", vision.getElementDeltaX());
        telemetry.addData("distance (in)", vision.getElementDistanceInches());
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
