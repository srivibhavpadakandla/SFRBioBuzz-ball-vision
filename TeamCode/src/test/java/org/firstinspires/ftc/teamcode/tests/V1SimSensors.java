package org.firstinspires.ftc.teamcode.tests;

import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.hardware.devices.SimTouchSensor;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.helperClasses.FieldGeometry;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Deque;
import java.util.List;
import java.util.Random;

/**
 * The devices V1 reads and drives that FTCodeSim does not simulate: the Logitech's ball detections, the
 * Limelight's hive tags, the beam breaks, the turret with its encoder and hall sensor, and the trigger.
 */
final class V1SimSensors {
    private static final double CAMERA_HALF_VIEW_DEGREES = 24;
    private static final double CAMERA_NEAREST = 5; // nearer than this the ball is under the camera
    private static final double CAMERA_FARTHEST = 72;
    private static final double TURRET_STICTION_POWER = 0.05;
    private static final double TURRET_START_TICKS = 300; // not at its zero, so it has to find it
    private static final double HALL_HALF_WIDTH_TICKS = 40;
    // A bare 6000 rpm motor spins too easily. With this, PollenLauncher's kF and kS give the speeds they were
    // tuned for on the real, heavier flywheel.
    private static final double FLYWHEEL_FREE_RPM = 4700;
    private static final double FLYWHEEL_STEP = 20; // ticks a second: a REV hub counts ticks over 50 ms
    private static final double SURGE_SECONDS = 0.3;
    private static final double BEAM_SECONDS = 0.12;
    private static final double BEAM_GAP_SECONDS = 0.18;
    // The Limelight's view as in HiveAimSimulationTest; where it is on our robot from the CAD, in inches: behind the
    // turret's axle, which is a little ahead of the robot's centre.
    private static final double HALF_VIEW_X = 27.25;
    private static final double HALF_VIEW_Y = 21;
    private static final double LIMELIGHT_HEIGHT = 15.1;
    private static final double LIMELIGHT_BEHIND_TURRET = 4.2;
    private static final double TURRET_AHEAD = 2;
    // The plate with four tags in a row on the bottom of each cell, from the CAD of the field. They go round the hive's
    // axle as it tips. On a raised cell they lean outward, to where the robot shoots from; from there their numbers go up
    // from left to right (by the notches in the plates, which are also on the sheets to print them from).
    private static final double RED_HIVE_X = 58;
    private static final double BLUE_HIVE_X = 83.5;
    private static final double AXLE_Y = 70.75;
    private static final double AXLE_HEIGHT = 43.95;
    private static final double TAGS_FROM_AXLE = 14.35;
    private static final double[] TAGS_TO_THE_RIGHT = {-6.5, -2.75, 2.75, 6.5};
    private static final double TIPS_DEGREES = 60;
    private static final double LOWERED_TAGS_DEGREES = -36; // seen from the axle: this far below level
    private static final double LOWERED_TAGS_LEAN_DEGREES = -30; // outward, so these lean inward
    private static final double TAGS_READABLE = Math.cos(Math.toRadians(70)); // not from further aside than this
    private static final double FRAME_SECONDS = 1 / 30.0;
    private static final double LATENCY_SECONDS = 0.04;

    final ElementVision camera = mock(ElementVision.class, withSettings().stubOnly());
    double turretDegreesPerSecond = 360; // at full power, a guess
    boolean limelightWorks = true;
    double flywheelSurge = 0; // ticks a second: how much faster it reads every other SURGE_SECONDS
    double ballModelSeconds = 0.25; // for one picture; a guess, nobody has timed the model on a Control Hub yet
    double webcamSeconds = 0.05; // a guess: a picture arrives, and gets its time, this long after it was taken
    // The Logitech sees every ball in its view exactly, unless a test sets these. Shares: 0.1 is a tenth.
    double tooFar = 0; // how much too far away it takes balls to be, of the distance; less than 0: too near
    double distanceNoise = 0; // how much its distances jump about that; two in three are within this
    double missedShare = 0; // of the balls in view, in each picture
    private final Random chance = new Random(7);
    private final Deque<double[]> intakeBeam = new ArrayDeque<>(); // {from, until}
    private final Deque<double[]> exitBeam = new ArrayDeque<>();
    private SimMotor intake;
    private SimMotor flywheel;
    private double now;
    private double turretTicks;
    private double turretPower;
    private double triggerVelocity;
    private Picture picture; // the one the model is busy with
    private Picture seen; // the last one it finished
    private double pictureReady;
    private double nextFrame;
    private LLResult waitingFrame;
    private double waitingFrameReady;
    private LLResult latestFrame;
    private double frameNumber;

    /** What the ball model finds in one picture of the Logitech. */
    private static final class Picture {
        final List<double[]> balls = new ArrayList<>(); // the pollen, nearest first: {tx, ahead of the camera} each
        final List<double[]> nectar = new ArrayList<>();
        final double takenSeconds;

        Picture(double takenSeconds) {
            this.takenSeconds = takenSeconds;
        }

        double[] nearest() {
            return balls.isEmpty() ? new double[] {Double.NaN, Double.NaN} : balls.get(0);
        }
    }

    void register(SimHardwareMap map) {
        intake = map.register(RobotConfig.INTAKE_MOTOR, new SimMotor(435, 384.5, map.getVoltageSensor()) {
            @Override
            public int getCurrentPosition() {
                return (int) Math.round(-turretTicks); // the turret's encoder is plugged into this port
            }
        });
        flywheel = map.register(RobotConfig.LAUNCH_MOTOR_POLLEN, new SimMotor(FLYWHEEL_FREE_RPM, 28, map.getVoltageSensor()) {
            @Override
            public double getVelocity() {
                double surge = now % (2 * SURGE_SECONDS) < SURGE_SECONDS ? flywheelSurge : 0;
                return Math.round((super.getVelocity() + surge) / FLYWHEEL_STEP) * FLYWHEEL_STEP;
            }
        });
        map.register(RobotConfig.TRIGGER_MOTOR, new SimMotor(6000, 28, map.getVoltageSensor()) {
            @Override
            public void setVelocity(double ticksPerSecond) { // FTCodeSim's motor ignores this
                triggerVelocity = ticksPerSecond;
                setPower(ticksPerSecond / 2800);
            }
        });
        CRServo turret = mock(CRServo.class, withSettings().stubOnly());
        doAnswer(call -> {
            turretPower = call.getArgument(0);
            return null;
        }).when(turret).setPower(anyDouble());
        map.register(RobotConfig.TURRET_SERVO_1, turret);
        map.register(RobotConfig.TURRET_SERVO_2, mock(CRServo.class, withSettings().stubOnly()));
        map.register(RobotConfig.TURRET_HALL, new SimTouchSensor() {
            @Override
            public boolean isPressed() {
                return Math.abs(turretTicks) < HALL_HALF_WIDTH_TICKS;
            }
        });
        map.register(RobotConfig.LIGHT, mock(ServoImplEx.class));
        map.register(RobotConfig.LOGITECH, mock(WebcamName.class));
        map.register(RobotConfig.INTAKE_QUEUE_BEAM, beam(intakeBeam));
        map.register(RobotConfig.POLLEN_EXIT_BEAM, beam(exitBeam));
        Limelight3A limelight = mock(Limelight3A.class, withSettings().stubOnly());
        when(limelight.getLatestResult()).thenAnswer(call -> latestFrame);
        map.register(RobotConfig.LIMELIGHT, limelight);
        when(camera.elementDetected()).thenAnswer(call -> !seen.balls.isEmpty());
        when(camera.getElementDeltaX()).thenAnswer(call -> seen.nearest()[0]);
        when(camera.getElementDistanceInches()).thenAnswer(call -> seen.nearest()[1]);
        when(camera.getElementColor()).thenAnswer(call -> seen.balls.isEmpty() ? "None" : "Yellow");
        when(camera.getPollenSeen()).thenAnswer(call -> seen.balls);
        when(camera.getPictureSeconds()).thenAnswer(call -> seen.takenSeconds);
        when(camera.getNextPictureSeconds()).thenAnswer(call -> picture.takenSeconds);
        when(camera.getNectarSeen()).thenAnswer(call -> seen.nectar);
    }

    void reset() {
        now = 0;
        turretTicks = TURRET_START_TICKS;
        turretPower = 0;
        triggerVelocity = 0;
        intakeBeam.clear();
        exitBeam.clear();
        picture = seen = new Picture(Double.NaN);
        pictureReady = 0;
        nextFrame = 0;
        waitingFrame = latestFrame = null;
    }

    void update(double dt, MotionVector robot, V1SimWorld world) {
        now += dt;
        if (!intakeIsOn()) {
            holdBallsInTheIntake(dt);
        }
        if (Math.abs(turretPower) >= TURRET_STICTION_POWER) {
            turretTicks += turretPower * turretDegreesPerSecond * Turret.ticksPerDegree() * dt;
        }
        lookForBalls(robot, world);
        lookAtHive(robot, world);
    }

    boolean intakeIsOn() {
        return intake != null && intake.getPower() > 0;
    }

    boolean triggerIsFeeding() {
        return triggerVelocity > 0 && intakeIsOn();
    }

    double flywheelSpeed() {
        return Math.abs(flywheel.getVelocity());
    }

    /** Left of the robot's front. */
    double turretRadians() {
        return Math.toRadians(turretTicks / Turret.ticksPerDegree());
    }

    void ballWentIn() {
        passBeam(intakeBeam);
    }

    void ballWentOut() {
        passBeam(exitBeam);
    }

    /** Balls pass one after another, however close together they were picked up. */
    private void passBeam(Deque<double[]> beam) {
        double from = beam.isEmpty() ? now : Math.max(now, beam.getLast()[1] + BEAM_GAP_SECONDS);
        beam.add(new double[] {from, from + BEAM_SECONDS});
    }

    /** With the intake off, the balls that are not past its beam yet stay where they are. */
    private void holdBallsInTheIntake(double dt) {
        for (double[] ball : intakeBeam) {
            if (ball[1] > now - dt) {
                ball[0] += dt;
                ball[1] += dt;
            }
        }
    }

    private DigitalChannel beam(Deque<double[]> passing) {
        DigitalChannel channel = mock(DigitalChannel.class, withSettings().stubOnly());
        when(channel.getState()).thenAnswer(call -> {
            while (!passing.isEmpty() && passing.getFirst()[1] < now - BEAM_GAP_SECONDS) {
                passing.removeFirst();
            }
            for (double[] ball : passing) {
                if (now >= ball[0] && now < ball[1]) {
                    return false; // broken
                }
            }
            return true;
        });
        return channel;
    }

    /** The ball model takes a while over a picture, and only then starts on the next. */
    private void lookForBalls(MotionVector robot, V1SimWorld world) {
        if (now < pictureReady) {
            return;
        }
        seen = picture;
        picture = takePicture(robot, world);
        pictureReady = now + webcamSeconds + ballModelSeconds;
    }

    /** The balls in the Logitech's view. */
    private Picture takePicture(MotionVector robot, V1SimWorld world) {
        Picture picture = new Picture(System.nanoTime() / 1e9 + webcamSeconds);
        double cameraX = robot.x + PickupGeometry.CAMERA_FORWARD_INCHES * Math.cos(robot.theta);
        double cameraY = robot.y + PickupGeometry.CAMERA_FORWARD_INCHES * Math.sin(robot.theta);
        for (V1SimWorld.Ball ball : world.balls) {
            double distance = Math.hypot(ball.x - cameraX, ball.y - cameraY);
            double tx = -PickupGeometry.headingChangeDegrees(robot.theta, Math.atan2(ball.y - cameraY, ball.x - cameraX));
            boolean isInView = ball.where == V1SimWorld.Where.FLOOR && Math.abs(tx) < CAMERA_HALF_VIEW_DEGREES
                    && distance > CAMERA_NEAREST && distance < CAMERA_FARTHEST;
            if (isInView && chance.nextDouble() >= missedShare) {
                double ahead = distance * Math.cos(Math.toRadians(tx)); // the real camera gives how far ahead
                double[] found = {tx, ahead * (1 + tooFar + distanceNoise * chance.nextGaussian())};
                (ball.isNectar ? picture.nectar : picture.balls).add(found);
            }
        }
        picture.balls.sort(Comparator.comparingDouble(ball -> ball[1]));
        return picture;
    }

    /** 30 frames a second of our hive's tags, each arriving LATENCY_SECONDS after it was taken. */
    private void lookAtHive(MotionVector robot, V1SimWorld world) {
        if (waitingFrame != null && now >= waitingFrameReady) {
            latestFrame = waitingFrame;
            waitingFrame = null;
        }
        if (now < nextFrame || waitingFrame != null) {
            return;
        }
        nextFrame = now + FRAME_SECONDS;
        waitingFrameReady = now + LATENCY_SECONDS;
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        for (FieldGeometry.Cell cell : FieldGeometry.Cell.values()) {
            for (int i = 0; i < FieldGeometry.TAGS_PER_CELL && limelightWorks; i++) {
                addTag(tags, robot, world, cell, i);
            }
        }
        LLResult frame = mock(LLResult.class, withSettings().stubOnly());
        when(frame.isValid()).thenReturn(!tags.isEmpty());
        when(frame.getTimestamp()).thenReturn(++frameNumber);
        when(frame.getCaptureLatency()).thenReturn(LATENCY_SECONDS * 1000);
        when(frame.getFiducialResults()).thenReturn(tags);
        waitingFrame = frame;
    }

    private void addTag(List<LLResultTypes.FiducialResult> tags, MotionVector robot, V1SimWorld world,
                        FieldGeometry.Cell cell, int i) {
        boolean isRed = world.alliance == RobotConfig.AllianceColor.RED;
        int outward = cell == FieldGeometry.Cell.FAR ? 1 : -1; // along y, away from the axle
        double raisedDegrees = TIPS_DEGREES * world.raised(cell == FieldGeometry.Cell.FAR);
        double fromAxle = Math.toRadians(LOWERED_TAGS_DEGREES + raisedDegrees);
        double lean = Math.toRadians(LOWERED_TAGS_LEAN_DEGREES + raisedDegrees);
        double looks = robot.theta + turretRadians();
        double dx = (isRed ? RED_HIVE_X : BLUE_HIVE_X) - outward * TAGS_TO_THE_RIGHT[i]
                - (robot.x + TURRET_AHEAD * Math.cos(robot.theta) - LIMELIGHT_BEHIND_TURRET * Math.cos(looks));
        double dy = AXLE_Y + outward * TAGS_FROM_AXLE * Math.cos(fromAxle)
                - (robot.y + TURRET_AHEAD * Math.sin(robot.theta) - LIMELIGHT_BEHIND_TURRET * Math.sin(looks));
        double height = AXLE_HEIGHT + TAGS_FROM_AXLE * Math.sin(fromAxle) - LIMELIGHT_HEIGHT;
        double distance = Math.hypot(Math.hypot(dx, dy), height);
        double facing = (-dy * outward * Math.sin(lean) + height * Math.cos(lean)) / distance; // 1: square on
        double left = Math.IEEEremainder(Math.atan2(dy, dx) - looks, 2 * Math.PI);
        double elevation = Math.asin(height / distance);
        double pitch = Math.toRadians(Turret.llCameraPitchDegrees);
        double ahead = Math.cos(elevation) * Math.cos(left);
        double right = -Math.cos(elevation) * Math.sin(left);
        double up = Math.sin(elevation);
        double forward = ahead * Math.cos(pitch) + up * Math.sin(pitch);
        double tx = Math.toDegrees(Math.atan(right / forward));
        double ty = Math.toDegrees(Math.atan((up * Math.cos(pitch) - ahead * Math.sin(pitch)) / forward));
        if (forward <= 0 || facing < TAGS_READABLE || Math.abs(tx) > HALF_VIEW_X || Math.abs(ty) > HALF_VIEW_Y) {
            return;
        }
        LLResultTypes.FiducialResult tag = mock(LLResultTypes.FiducialResult.class, withSettings().stubOnly());
        when(tag.getFiducialId()).thenReturn(FieldGeometry.tagBase(isRed, cell) + i);
        when(tag.getTargetXDegrees()).thenReturn(tx);
        when(tag.getTargetYDegrees()).thenReturn(ty);
        when(tag.getTargetArea()).thenReturn(1000 * facing / (distance * distance));
        tags.add(tag);
    }
}
