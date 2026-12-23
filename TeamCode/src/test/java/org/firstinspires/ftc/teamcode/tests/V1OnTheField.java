package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.After;

/** Version 1 on the simulated field, for the tests that extend this. It starts where they say, with A held. */
public abstract class V1OnTheField {
    final V1SimDrivetrain drivetrain = new V1SimDrivetrain(PickupSimulation.drivetrainConfig());
    final V1SimSensors sensors = new V1SimSensors();
    final PickupSimulation sim = new PickupSimulation(drivetrain, sensors.camera);
    V1SimWorld world;
    private V1VisionCollectShoot opMode;

    @After
    public void tearDown() {
        opMode.stop();
    }

    void start(double x, double y, double headingDegrees) {
        start(x, y, headingDegrees, RobotConfig.AllianceColor.RED);
    }

    void start(double x, double y, double headingDegrees, RobotConfig.AllianceColor alliance) {
        start(new Robot(sensors.camera, x, y, headingDegrees, alliance));
    }

    void start(Robot robot) {
        opMode = robot;
        sensors.register(sim.hardwareMap);
        world = new V1SimWorld(drivetrain, sensors, 1);
        world.alliance = robot.alliance();
        sim.hardwareMap.register(world);
        sim.start(robot);
        sim.gamepad.a = true;
    }

    /** These balls on the floor, and no others. */
    void putBalls(double[][] places) {
        world.balls.clear();
        for (double[] place : places) {
            V1SimWorld.Ball ball = new V1SimWorld.Ball();
            ball.x = place[0];
            ball.y = place[1];
            world.balls.add(ball);
        }
    }

    /** And this nectar, which the robot can't take in. */
    void putNectar(double[][] places) {
        for (double[] place : places) {
            V1SimWorld.Ball ball = new V1SimWorld.Ball();
            ball.isNectar = true;
            ball.x = place[0];
            ball.y = place[1];
            world.balls.add(ball);
        }
    }

    /** The op mode with the simulated camera, for an alliance and a start spot of our choice. */
    static class Robot extends V1VisionCollectShoot {
        private final ElementVision camera;
        private final Pose startsAt;

        Robot(ElementVision camera, double x, double y, double headingDegrees, RobotConfig.AllianceColor alliance) {
            this.camera = camera;
            startsAt = poseFactory.of(x, y, headingDegrees);
            allianceColor = alliance;
        }

        RobotConfig.AllianceColor alliance() {
            return allianceColor;
        }

        @Override
        protected ElementVision openVision() {
            return camera;
        }

        @Override
        protected Pose startPose() {
            return startsAt;
        }
    }
}
