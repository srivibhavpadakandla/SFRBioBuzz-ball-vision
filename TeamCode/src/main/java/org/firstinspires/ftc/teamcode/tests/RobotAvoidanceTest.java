package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.avoidance.RobotAvoidance;

import java.util.List;

import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

/**
 * Checks robot avoidance before trusting it in a match. Start the robot at the field centre
 * facing +x (72, 72, 0). Place another robot (or a red/blue sign at least 6.5 in wide) at a
 * tape-measured spot and compare it with "Robot 1" on the Driver Station.
 *
 * <p>Drive with gamepad 1: left stick moves, right stick turns. Driving is not changed by
 * avoidance here; this only shows what the camera sees.
 */
@TeleOp(name = "Robot Avoidance Test", group = "Tests")
public class RobotAvoidanceTest extends OpMode {
    private Drivetrain drivetrain;
    private RobotAvoidance avoidance;
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void init() {
        drivetrain = new Drivetrain(hardwareMap);
        drivetrain.follower.setPose(PoseFactory.degrees().of(72, 72, 0));
        avoidance = new RobotAvoidance(hardwareMap,
                new Configuration(11.5, new Bounds(new Node2D(0, 0), 141.5, 141.5)));
        telemetry.addLine(avoidance.hasCamera() ? "Camera found. Start at (72, 72) facing +x."
                : "No camera: " + avoidance.problem());
        telemetry.update();
    }

    @Override
    public void start() {
        clock.reset();
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        Pose here = drivetrain.follower.pose();
        avoidance.update(here.x(), here.y(), here.heading(), clock.seconds());
        drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        telemetry.addData("Camera avoidance", avoidance.isEnabled() ? "ON" : "OFF");
        telemetry.addData("Signs in this frame", avoidance.lastFrameSightings());
        List<double[]> robots = avoidance.robots();
        telemetry.addData("Robots mapped", robots.size());
        for (int i = 0; i < robots.size(); i++) {
            double[] p = robots.get(i);
            telemetry.addData("Robot " + (i + 1), "x %.1f  y %.1f  (%.1f in from us)",
                    p[0], p[1], Math.hypot(p[0] - here.x(), p[1] - here.y()));
        }
        telemetry.addData("Us", "x %.1f  y %.1f  heading %.0f deg", here.x(), here.y(), Math.toDegrees(here.heading()));
        if (!avoidance.problem().isEmpty()) {
            telemetry.addData("Problem", avoidance.problem());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drivetrain != null) {
            drivetrain.stop();
        }
        if (avoidance != null) {
            avoidance.close();
        }
    }
}
