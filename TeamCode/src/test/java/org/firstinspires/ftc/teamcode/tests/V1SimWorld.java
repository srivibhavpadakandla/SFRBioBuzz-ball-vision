package org.firstinspires.ftc.teamcode.tests;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.devices.SimHardwareMechanism;
import org.firstinspires.ftc.teamcode.robot.FieldObstacles;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation2d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;
import org.psilynx.psikit.core.wpi.math.Translation3d;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * The part of the BIOBUZZ field that FTCodeSim leaves out: pollen on the floor, the intake picking it up,
 * shots at our hive and the hive tipping, plus the hive frames and flowers as things to bump into.
 * Units are Pedro's (inches, radians). It only draws and moves things: every decision is the robot code's.
 * Rough on purpose: balls don't roll, any nectar lies on the floor from the start, and there are no other robots.
 */
final class V1SimWorld implements SimHardwareMechanism {
    static final int POLLEN = 24;
    static final int ROBOT_HOLDS = 4;
    static final int BALLS_TO_TIP = 8; // pollen, as HiveTracker says
    static final double ROBOT_HALF = 8.1; // the CAD, with the flower ramp folded up as the program keeps it
    private static final double BALL_RADIUS = 1.4;
    private static final double NECTAR_RADIUS = 1.8;
    // The intake, from the CAD: soft 2.5 in wheels on an axle 7.6 in ahead of the robot's centre and 3.6 in up,
    // between two plates 5 in to each side. The wheels first touch a ball when it is INTAKE_FAR ahead.
    private static final double INTAKE_FAR = 9.1;
    private static final double INTAKE_NEAR = 3.9;
    private static final double INTAKE_HALF_WIDTH = 5 - BALL_RADIUS;
    private static final double CENTRE = FieldObstacles.FIELD_INCHES / 2;
    private static final double INCHES_PER_METRE = 39.37;
    // Hive frames, then flowers: {x0, y0, x1, y1}, as in FieldObstacles.
    private static final double[][] STRUCTURES = {{46, 50, 48.6, 91.4}, {93.9, 50, 96.5, 91.4},
            {43.4, 137.7, 50.1, 141.5}, {137.7, 91.4, 141.5, 98.1}, {91.15, 0, 97.8, 3.8}, {0, 43.65, 3.8, 50.35}};
    private static final double SHOT_SECONDS = ShooterConfig.shotTime;
    private static final double SHOT_EVERY_SECONDS = 0.4;
    private static final double SHOOTER_HEIGHT = 14;
    private static final double CELL_RADIUS = 7; // a shot landing this near the middle of the cell goes in
    private static final double SHOT_ARC = 20;
    // The red hive in AdvantageScope's field model: its axle, how far it tips, and its raised side. (Blue's isn't drawn.)
    private static final double[] HIVE_AXLE = {58, 70.75, 43.95};
    private static final double HIVE_TIPS_RADIANS = 1.03;
    private static final double HIVE_TIP_SECONDS = 0.6;
    private static final double OPENING_HEIGHT = 58;
    private static final double BALLS_REST_FROM_AXLE = 8.75;
    private static final double BALLS_REST_HEIGHT = 49.5;

    enum Where { FLOOR, ROBOT, FLYING, HIVE }

    static final class Ball {
        boolean isNectar; // the robot can't take it in: it pushes it along, and takes no pollen in while it is at the intake
        double x;
        double y;
        Where where = Where.FLOOR;
        double[] from;
        double[] to;
        double flying;
    }

    private final V1SimDrivetrain drivetrain;
    private final V1SimSensors sensors;
    private final long seed;
    private int nectar = 0;
    private Random random;
    private double sinceShot;
    final List<Ball> balls = new ArrayList<>();
    RobotConfig.AllianceColor alliance = RobotConfig.AllianceColor.RED;
    private boolean farSideUp; // of our hive: the side away from the audience
    private double hiveTurned; // 0 = audience side up, 1 = far side up
    double seconds;
    int picked;
    int shots;
    int scored;
    int tips;
    double nectarPushedInches;

    V1SimWorld(V1SimDrivetrain drivetrain, V1SimSensors sensors, long seed) {
        this.drivetrain = drivetrain;
        this.sensors = sensors;
        this.seed = seed;
        reset();
    }

    /** Back to the start of a run: the same seed gives the same balls. */
    @Override
    public void reset() {
        random = new Random(seed);
        balls.clear();
        for (int i = 0; i < POLLEN + nectar; i++) {
            Ball ball = new Ball();
            ball.isNectar = i >= POLLEN;
            dropOnFloor(ball, random.nextDouble() * FieldObstacles.FIELD_INCHES, random.nextDouble() * FieldObstacles.FIELD_INCHES);
            balls.add(ball);
        }
        setFarSideUp(random.nextBoolean());
        sinceShot = 0;
        seconds = 0;
        picked = shots = scored = tips = 0;
        nectarPushedInches = 0;
        sensors.reset();
    }

    /** Starts again, now and later with so many nectar balls on the floor too. */
    void resetWithNectar(int nectarBalls) {
        nectar = nectarBalls;
        reset();
    }

    @Override
    public void update(double secondsPassed) {
        double dt = Math.min(secondsPassed, V1SimDrivetrain.LONGEST_LOOP_SECONDS);
        seconds += dt;
        sinceShot += dt;
        MotionVector robot = drivetrain.getPosition();
        for (Ball ball : balls) {
            if (ball.where == Where.FLOOR) {
                meetRobot(ball, robot);
            } else if (ball.where == Where.FLYING) {
                fly(ball, dt);
            }
        }
        shootIfFed(robot);
        tipIfHeavy();
        double turnLeft = (farSideUp ? 1 : 0) - hiveTurned;
        hiveTurned += Math.copySign(Math.min(Math.abs(turnLeft), dt / HIVE_TIP_SECONDS), turnLeft);
        sensors.update(dt, robot, this);
        log(robot);
    }

    void setFarSideUp(boolean isUp) {
        farSideUp = isUp;
        hiveTurned = isUp ? 1 : 0;
    }

    boolean isFarSideUp() {
        return farSideUp;
    }

    int count(Where where) {
        int n = 0;
        for (Ball ball : balls) {
            n += ball.where == where ? 1 : 0;
        }
        return n;
    }

    /** {x, y} of our hive's raised cell. */
    double[] upCell() {
        return new double[] {hiveX(),
                farSideUp ? V1VisionCollectShoot.FAR_CELL_Y : V1VisionCollectShoot.AUDIENCE_CELL_Y};
    }

    /** 1 for a cell of our hive that is up, 0 for one that is down, in between while it tips. */
    double raised(boolean far) {
        return far ? hiveTurned : 1 - hiveTurned;
    }

    private double hiveX() {
        return alliance == RobotConfig.AllianceColor.RED ? V1VisionCollectShoot.RED_HIVE_X : V1VisionCollectShoot.BLUE_HIVE_X;
    }

    // ---------------- robot against the field ----------------

    /** The robot as a turned square against each structure (separating axes). */
    static boolean hitsStructure(double x, double y, double heading) {
        for (double[] box : STRUCTURES) {
            if (hits(box, x, y, heading)) {
                return true;
            }
        }
        return false;
    }

    static boolean hits(double[] box, double x, double y, double heading) {
        double c = Math.abs(Math.cos(heading));
        double s = Math.abs(Math.sin(heading));
        double reach = ROBOT_HALF * (c + s);
        double halfX = (box[2] - box[0]) / 2;
        double halfY = (box[3] - box[1]) / 2;
        double dx = x - (box[0] + halfX);
        double dy = y - (box[1] + halfY);
        double ahead = Math.abs(dx * Math.cos(heading) + dy * Math.sin(heading));
        double aside = Math.abs(-dx * Math.sin(heading) + dy * Math.cos(heading));
        return Math.abs(dx) < halfX + reach && Math.abs(dy) < halfY + reach
                && ahead < ROBOT_HALF + halfX * c + halfY * s && aside < ROBOT_HALF + halfX * s + halfY * c;
    }

    // ---------------- balls ----------------

    private void meetRobot(Ball ball, MotionVector robot) {
        double cos = Math.cos(robot.theta);
        double sin = Math.sin(robot.theta);
        double ahead = (ball.x - robot.x) * cos + (ball.y - robot.y) * sin;
        double left = -(ball.x - robot.x) * sin + (ball.y - robot.y) * cos;
        boolean isAtTheIntake = ahead > 0 && Math.abs(left) < INTAKE_HALF_WIDTH;
        boolean fitsIn = !ball.isNectar && count(Where.ROBOT) < ROBOT_HOLDS && !nectarIsAtTheIntake(robot);
        if (fitsIn && isAtTheIntake && ahead > INTAKE_NEAR && ahead < INTAKE_FAR && sensors.intakeIsOn()) {
            ball.where = Where.ROBOT;
            picked++;
            sensors.ballWentIn();
            return;
        }
        double edge = ROBOT_HALF + (ball.isNectar ? NECTAR_RADIUS : BALL_RADIUS);
        double end = isAtTheIntake ? INTAKE_FAR : edge; // the frame is open there, so its wheels push the ball
        if (Math.abs(ahead) >= end || Math.abs(left) >= edge) {
            return;
        }
        if (end - Math.abs(ahead) < edge - Math.abs(left)) { // pushed out by the nearest side
            ahead = Math.copySign(end, ahead);
        } else {
            left = Math.copySign(edge, left);
        }
        double x = onField(robot.x + ahead * cos - left * sin);
        double y = onField(robot.y + ahead * sin + left * cos);
        nectarPushedInches += ball.isNectar ? Math.hypot(x - ball.x, y - ball.y) : 0;
        ball.x = x;
        ball.y = y;
    }

    /** Nectar that the robot pushes along in front of its wheels keeps pollen out. */
    private boolean nectarIsAtTheIntake(MotionVector robot) {
        for (Ball ball : balls) {
            double ahead = (ball.x - robot.x) * Math.cos(robot.theta) + (ball.y - robot.y) * Math.sin(robot.theta);
            double left = -(ball.x - robot.x) * Math.sin(robot.theta) + (ball.y - robot.y) * Math.cos(robot.theta);
            if (ball.isNectar && ahead > 0 && ahead < INTAKE_FAR + BALL_RADIUS && Math.abs(left) < INTAKE_HALF_WIDTH + NECTAR_RADIUS) {
                return true;
            }
        }
        return false;
    }

    private void shootIfFed(MotionVector robot) {
        if (!sensors.triggerIsFeeding() || sinceShot < SHOT_EVERY_SECONDS) {
            return;
        }
        for (Ball ball : balls) {
            if (ball.where == Where.ROBOT) {
                shoot(ball, robot);
                return;
            }
        }
    }

    /**
     * Goes where the turret points, as far as the flywheel's speed takes it. ShooterConfig sets that for the
     * nearer side of the hive, whether it is the raised one or not.
     */
    private void shoot(Ball ball, MotionVector robot) {
        double wanted = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        double nearerSide = Math.min(Math.abs(V1VisionCollectShoot.AUDIENCE_CELL_Y - robot.y),
                Math.abs(V1VisionCollectShoot.FAR_CELL_Y - robot.y));
        double range = Math.hypot(hiveX() - robot.x, nearerSide)
                * Math.pow(sensors.flywheelSpeed() / wanted, 2);
        double direction = robot.theta + sensors.turretRadians();
        ball.where = Where.FLYING;
        ball.flying = 0;
        ball.from = new double[] {robot.x, robot.y};
        ball.to = new double[] {robot.x + range * Math.cos(direction), robot.y + range * Math.sin(direction)};
        shots++;
        sinceShot = 0;
        sensors.ballWentOut();
    }

    private void fly(Ball ball, double dt) {
        ball.flying += dt / SHOT_SECONDS;
        if (ball.flying < 1) {
            return;
        }
        double[] cell = upCell();
        if (Math.hypot(ball.to[0] - cell[0], ball.to[1] - cell[1]) < CELL_RADIUS) {
            ball.where = Where.HIVE;
            ball.x = cell[0];
            ball.y = cell[1];
            scored++;
        } else {
            dropOnFloor(ball, ball.to[0], ball.to[1]);
        }
    }

    /** Enough balls in the raised cell tip the hive: they spill out and the other side comes up. */
    private void tipIfHeavy() {
        if (count(Where.HIVE) < BALLS_TO_TIP) {
            return;
        }
        for (Ball ball : balls) {
            if (ball.where == Where.HIVE) {
                dropOnFloor(ball, ball.x + random.nextGaussian() * 20, ball.y + random.nextGaussian() * 20);
            }
        }
        farSideUp = !farSideUp;
        tips++;
    }

    private void dropOnFloor(Ball ball, double x, double y) {
        ball.where = Where.FLOOR;
        ball.x = onField(x);
        ball.y = onField(y);
        for (double[] box : STRUCTURES) { // not inside a hive frame or flower
            if (ball.x > box[0] - BALL_RADIUS && ball.x < box[2] + BALL_RADIUS
                    && ball.y > box[1] - BALL_RADIUS && ball.y < box[3] + BALL_RADIUS) {
                ball.x = onField(box[0] - BALL_RADIUS > CENTRE ? box[0] - BALL_RADIUS : box[2] + BALL_RADIUS);
            }
        }
    }

    private static double onField(double value) {
        return Math.max(BALL_RADIUS, Math.min(FieldObstacles.FIELD_INCHES - BALL_RADIUS, value));
    }

    // ---------------- what AdvantageScope draws ----------------

    /** AdvantageScope's 2026-27 FTC field: metres from the middle of the field, +y away from the red wall. */
    static Translation3d toAdvantageScope(double x, double y, double z) {
        return new Translation3d(-(y - CENTRE) / INCHES_PER_METRE, (x - CENTRE) / INCHES_PER_METRE, z / INCHES_PER_METRE);
    }

    private void log(MotionVector robot) {
        Logger.recordOutput("Sim/Pollen", draw(false, robot));
        Logger.recordOutput("Sim/Nectar", draw(true, robot));
        Translation3d at = toAdvantageScope(robot.x, robot.y, 0);
        Logger.recordOutput("Sim/Robot", new Pose2d(at.getX(), at.getY(), new Rotation2d(robot.theta + Math.PI / 2)));
        double aim = robot.theta + sensors.turretRadians();
        Logger.recordOutput("Sim/Turret aim", new Translation3d[] {toAdvantageScope(robot.x, robot.y, SHOOTER_HEIGHT),
                toAdvantageScope(robot.x + 40 * Math.cos(aim), robot.y + 40 * Math.sin(aim), OPENING_HEIGHT)});
        Logger.recordOutput("Sim/Red hive", new Pose3d(toAdvantageScope(HIVE_AXLE[0], HIVE_AXLE[1], HIVE_AXLE[2]),
                new Rotation3d(0, hiveTurned * HIVE_TIPS_RADIANS, 0)));
        Logger.recordOutput("Sim/Holding", count(Where.ROBOT));
        Logger.recordOutput("Sim/Picked up", picked);
        Logger.recordOutput("Sim/Shots", shots);
        Logger.recordOutput("Sim/Scored", scored);
        Logger.recordOutput("Sim/Tips", tips);
        Logger.recordOutput("Sim/Touching hive or flower seconds", drivetrain.touchingSeconds());
    }

    private Translation3d[] draw(boolean isNectar, MotionVector robot) {
        List<Translation3d> drawn = new ArrayList<>();
        int held = 0;
        int inHive = 0;
        for (Ball ball : balls) {
            if (ball.isNectar == isNectar) {
                drawn.add(draw(ball, robot, ball.where == Where.ROBOT ? held++ : ball.where == Where.HIVE ? inHive++ : 0));
            }
        }
        return drawn.toArray(new Translation3d[0]);
    }

    /** slot puts balls that are in the same place next to each other. */
    private Translation3d draw(Ball ball, MotionVector robot, int slot) {
        double ballWidth = 2 * BALL_RADIUS;
        switch (ball.where) {
            case ROBOT:
                double ahead = (slot - 1.5) * ballWidth;
                return toAdvantageScope(robot.x + ahead * Math.cos(robot.theta), robot.y + ahead * Math.sin(robot.theta), 8);
            case HIVE:
                return toAdvantageScope(HIVE_AXLE[0] + (slot - 2) * ballWidth,
                        HIVE_AXLE[1] + (farSideUp ? BALLS_REST_FROM_AXLE : -BALLS_REST_FROM_AXLE), BALLS_REST_HEIGHT);
            case FLYING:
                double s = ball.flying;
                return toAdvantageScope(ball.from[0] + (ball.to[0] - ball.from[0]) * s,
                        ball.from[1] + (ball.to[1] - ball.from[1]) * s,
                        SHOOTER_HEIGHT + (OPENING_HEIGHT - SHOOTER_HEIGHT) * s + 4 * SHOT_ARC * s * (1 - s));
            default:
                return toAdvantageScope(ball.x, ball.y, ball.isNectar ? NECTAR_RADIUS : BALL_RADIUS);
        }
    }
}
