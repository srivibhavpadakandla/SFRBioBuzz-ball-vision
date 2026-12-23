package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.codeblooded.ftcodesim.ascope.boundaries.FieldBoundary;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * FTCodeSim's mecanum, but speeding up, driving and braking as the team's Pedro tuner measured on the real
 * robot: FTCodeSim's own formula drives about twice as fast at part power, and slow diagonal drives never
 * start. It also stops at the hive frames and flowers.
 */
final class V1SimDrivetrain extends SimulatedMecanum {
    private static final double STEP_SECONDS = 0.005; // one long step would jump through things
    /** If this computer is too busy to run the robot's program in time, the field waits for it. */
    static final double LONGEST_LOOP_SECONDS = 0.05;
    // How long it takes to get up to speed: what the tuner measured, worked back from the gains in Constants.
    private static final double FORWARD_SECONDS = 0.28;
    private static final double STRAFE_SECONDS = 0.55;
    private static final double TURN_SECONDS = 0.14;
    private static final double FRICTION_POWER = 0.04; // a wheel does not turn on less
    private static final RobotGeometry OUTLINE = new RobotGeometry(2 * V1SimWorld.ROBOT_HALF, 2 * V1SimWorld.ROBOT_HALF, 0, 0);
    private final SimMecanumConfig config;
    private double touchingSeconds;
    double[] unknownObstacle; // {x0, y0, x1, y1}: in the way but not on the robot's map, as another robot; or null

    V1SimDrivetrain(SimMecanumConfig config) {
        super(config);
        this.config = config;
    }

    /** How long the robot has spent pushing against a wall, a hive frame, a flower or the unknown obstacle. */
    double touchingSeconds() {
        return touchingSeconds;
    }

    @Override
    public void reset() {
        super.reset();
        touchingSeconds = 0;
    }

    @Override
    public void update(double secondsPassed) {
        double dt = Math.min(secondsPassed, LONGEST_LOOP_SECONDS);
        int steps = Math.max(1, (int) Math.ceil(dt / STEP_SECONDS));
        for (int i = 0; i < steps; i++) {
            step(dt / steps);
        }
        velocity.logV("Mecanum/velocity");
        position.log("Mecanum/position", config.robotModel);
    }

    private void step(double dt) {
        double fl = wheel(0);
        double fr = wheel(1);
        double bl = wheel(2);
        double br = wheel(3);
        double topForward = Constants.foresightConfig.maxAchievableForwardVelocity.get();
        double topStrafe = Constants.foresightConfig.maxAchievableStrafeVelocity.get();
        Matrix linear = Constants.foresightConfig.linearBrakeCoefficients.get();
        Matrix quadratic = Constants.foresightConfig.quadraticBrakeCoefficients.get();
        Vector2D turnBrake = Constants.foresightConfig.headingBrakeCoefficients.get();

        MotionVector moving = velocity.toRobotFrame(position.theta);
        double x = towards((fl + fr + bl + br) / 4 * topForward, moving.x, FORWARD_SECONDS, linear.get(0, 0), quadratic.get(0, 0), dt);
        double y = towards((-fl + fr + bl - br) / 4 * topStrafe, moving.y, STRAFE_SECONDS, linear.get(1, 1), quadratic.get(1, 1), dt);
        double turn = towards((-fl + fr - bl + br) / 4 * config.maxAngularVelocity, moving.theta, TURN_SECONDS, turnBrake.x(), turnBrake.y(), dt);
        velocity = new MotionVector(x, y, turn).toFieldFrame(position.theta);
        move(dt);
    }

    /** What is left of a wheel's power after friction, from -1 to 1. */
    private double wheel(int motor) {
        double power = motors[motor].getPower() * hardwareMap.getVoltage() / config.nominalVoltage;
        return Math.signum(power) * Math.max(0, Math.abs(power) - FRICTION_POWER) / (1 - FRICTION_POWER);
    }

    /**
     * One step from its speed to the one its power gives. Slowing down is as the tuner measured braking: from
     * speed v to a stop within linear * v + quadratic * v * v.
     */
    private static double towards(double wanted, double speed, double seconds, double linear, double quadratic, double dt) {
        double change = wanted - speed;
        boolean slowingDown = change * speed < 0;
        return speed + dt * change / (slowingDown ? linear + 2 * quadratic * Math.abs(change) : seconds);
    }

    /** One step, sliding along whatever is in the way. */
    private void move(double dt) {
        MotionVector wanted = position.step(velocity, dt);
        MotionVector inside = FieldBoundary.closestInBoundsPosition(wanted, OUTLINE, config.field.boundary);
        boolean inTheWay = isInTheWay(inside);
        if (inTheWay || inside.x != wanted.x || inside.y != wanted.y) {
            touchingSeconds += dt;
        }
        MotionVector next = inTheWay ? slide(inside) : inside;
        velocity = new MotionVector(next.x == wanted.x ? velocity.x : 0, next.y == wanted.y ? velocity.y : 0,
                next.theta == wanted.theta ? velocity.theta : 0);
        position = next;
    }

    private MotionVector slide(MotionVector wanted) {
        MotionVector[] choices = {new MotionVector(wanted.x, wanted.y, position.theta),
                new MotionVector(wanted.x, position.y, wanted.theta), new MotionVector(position.x, wanted.y, wanted.theta),
                new MotionVector(wanted.x, position.y, position.theta), new MotionVector(position.x, wanted.y, position.theta)};
        for (MotionVector choice : choices) {
            if (!isInTheWay(choice)) {
                return choice;
            }
        }
        return position;
    }

    private boolean isInTheWay(MotionVector robot) {
        return V1SimWorld.hitsStructure(robot.x, robot.y, robot.theta)
                || unknownObstacle != null && V1SimWorld.hits(unknownObstacle, robot.x, robot.y, robot.theta);
    }
}
