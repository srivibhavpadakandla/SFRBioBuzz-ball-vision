package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.LynxUtil;

import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

/**
 * Element Vision Test, plus shooting. Hold A: the robot finds pollen and picks it up as in that test,
 * counting the balls inside with the storage beam breaks. Once it has FULL balls, or has some and after a full
 * turn knows of no more pollen it can drive straight at, it drives on a Bass route to the nearer of our two close
 * shooting spots and shoots until empty, then goes back to collecting. Let go of A and all of that stops.
 * The turret aims at our hive from the odometry the whole time, inside its cable-safe travel. The flywheel
 * speed is the team's own (ShooterConfig, from how far the hive is). Both come from where Pedro says the
 * robot is, so the robot has to start where the teleop starts, or carry its position over from an auto.
 * On the way to the shooting spot the turret already turns to where the hive will be from there.
 * If the flywheel or turret does not get ready it stops trying until A is let go.
 * If it drives over DRIVES_TO_FEEL_FULL balls in a row and counts none of them, it takes itself to be full: a
 * ball that the beam break missed would otherwise keep it collecting for good.
 * Like the teleop, it leaves the pollen gate alone. In init, press X for blue or B for red.
 * Needs everything the competition teleop needs, plus the "logitech" webcam.
 */
@TeleOp(name = "Ball Collect And Shoot Test", group = "Tests")
public class BallCollectAndShootTest extends ElementVisionTest {
    static final double EMPTY_AFTER_FEEDING_SECONDS = 2; // the team's auto takes 1.7 to shoot four
    static final double GIVE_UP_WAITING_SECONDS = 4; // for the next ball to go, with a turret that has stopped turning
    private static final double TURNING_DEGREES = 20; // in that time; a turret that turns less is only shaking
    static final int FULL = 4; // balls; the team's auto shoots four
    static final int DRIVES_TO_FEEL_FULL = 5; // not fewer: now and then it remembers a ball that is gone

    private final DataStorage dataStorage = new DataStorage();
    protected RobotConfig.AllianceColor allianceColor = RobotConfig.AllianceColor.RED;
    private Trigger trigger;
    private PollenLauncher launcher;
    protected Turret turret;
    private ShooterConfig shooterConfig;
    private Storage storage;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime waitingTimer = new ElapsedTime();
    private double feedingSeconds = 0; // in all since the count last changed: it can feed on and off
    private boolean shooting = false;
    private boolean feeding = false;
    private boolean cannotShoot = false; // until A is let go
    private boolean goingToShoot = false; // from full (or no more pollen in sight) until empty
    protected boolean turretOnTarget = false;
    private double turretWasAtTicks = 0;
    private int lastCount = 0;
    private int drivesForNothing = 0; // over a ball, in a row, without the count changing

    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.AUTO); // as the teleop does
        super.init();
        robot.initLaunchMotor(hardwareMap);
        robot.initTurret(hardwareMap);
        robot.initStorageBeams(hardwareMap);
        robot.initLights(hardwareMap);
        trigger = new Trigger(robot.triggerMotor);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        storage = new Storage(robot, new Lights(robot.light));
        storage.setAmt(0); // only balls picked up in this run are counted, and shot
    }

    @Override
    public void init_loop() {
        super.init_loop();
        if (gamepad1.xWasPressed()) {
            allianceColor = RobotConfig.AllianceColor.BLUE;
        } else if (gamepad1.bWasPressed()) {
            allianceColor = RobotConfig.AllianceColor.RED;
        }
        telemetry.addData("alliance (X blue, B red)", allianceColor);
    }

    @Override
    public void start() {
        super.start();
        turret.restartTimer();
    }

    @Override
    public void loop() {
        super.loop();
        telemetry.addData("alliance", allianceColor);
        telemetry.addData("balls inside", storage.getAmt());
        telemetry.addData("turret on the hive", turretOnTarget);
        telemetry.addData("flywheel target / actual", "%.0f / %.0f",
                Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]),
                launcher.getCurrVelocity());
        telemetry.addData("shooting", !shooting ? "no" : feeding ? "firing" : "waiting for flywheel and turret");
    }

    @Override
    public void stop() {
        super.stop();
        if (trigger != null) {
            trigger.stopFiring();
        }
        if (launcher != null) {
            launcher.stopShooter();
        }
        if (turret != null) {
            turret.stopTurret();
        }
    }

    /** As the competition teleop starts: where the auto left the robot, or the teleop's own start spot. */
    @Override
    protected Pose startPose() {
        return dataStorage.hasPose() ? dataStorage.getPoseStoragePose() : poseFactory.of(132.75, 133, 0);
    }

    @Override
    protected void afterFollowerUpdate(Follower follower) {
        updateShooter(follower);
    }

    @Override
    protected String standStillReason() {
        if (cannotShoot) {
            return "CANNOT SHOOT: flywheel or turret not ready (let go of A)";
        }
        if (shooting) {
            return "shooting at the hive";
        }
        return null;
    }

    @Override
    protected boolean isFeeding() {
        return feeding;
    }

    /** Flywheel, ball count, turret and trigger, every loop. */
    private void updateShooter(Follower follower) {
        shooterConfig.calculateShootingConfig(follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        int before = storage.getAmt();
        storage.readBeamBreaks();
        if (storage.getAmt() > before) {
            leftAlone.forget(); // one went in
        }
        if (storage.getAmt() != lastCount) {
            lastCount = storage.getAmt();
            drivesForNothing = 0;
            feedingSeconds = 0;
            waitingTimer.reset();
        }
        launcher.setLauncher();
        if (storage.getAmt() == 0) {
            goingToShoot = false;
        }
        Pose here = follower.pose();
        Pose spot = shootSpot(here);
        boolean isAtSpot = PickupGeometry.isAt(here, spot);
        boolean onTheWay = goingToShoot && !isAtSpot;
        aimTurret(onTheWay ? spot : here, onTheWay);

        cannotShoot = cannotShoot && gamepad1.a;
        shooting = !cannotShoot && goingToShoot && isAtSpot && !isDriverDriving()
                && shouldShoot(gamepad1.a, storage.getAmt(), follower.isBusy());
        feeding = false;
        if (shooting) {
            feeding = trigger.fire(launcher.goodShooterConfig(), turretOnTarget);
        } else {
            trigger.stopFiring();
        }
        giveUpIfNothingHappens();
    }

    @Override
    protected boolean isCountingBalls() {
        return true;
    }

    @Override
    protected void droveOverABall() {
        drivesForNothing++;
        if (drivesForNothing >= DRIVES_TO_FEEL_FULL) {
            storage.setAmt(FULL);
        }
    }

    /**
     * Turret aimed at our hive from the odometry, slowly and inside its cable-safe travel (Turret.aimAtTicks),
     * the whole time. Aims as from the pose it is given: the robot's, or on the way there the shooting spot, so
     * that it is ready when the robot gets there.
     */
    protected void aimTurret(Pose from, boolean onTheWay) {
        if (turret.getTurretState() == Turret.TurretState.LOCALIZING) {
            turret.updateTurret(); // finds its zero with the hall sensor first
            turretOnTarget = false;
            return;
        }
        double[] toHive = Drivetrain.getPedroDistanceToHive(from, allianceColor);
        double target = Turret.ticksToward(toHive[0], toHive[1], Math.toDegrees(from.heading()));
        turretOnTarget = turret.aimAtTicks(target) && Turret.isReachable(target);
    }

    /** Full, or holding some and no pollen anywhere round: go and shoot. Otherwise keep collecting. */
    @Override
    protected Pose destination(Pose here) {
        int balls = storage.getAmt();
        if (balls >= FULL || (balls > 0 && searchedAllRound(here))) {
            goingToShoot = true;
        }
        return goingToShoot && gamepad1.a && !cannotShoot ? shootSpot(here) : null;
    }

    /** Where to shoot from: here, the nearer of our two close spots. */
    protected Pose shootSpot(Pose here) {
        return nearestShootSpot(here, allianceColor);
    }

    /**
     * The nearer of our two close-range shooting spots, the same ones Drivetrain.drivetrainGoToBestShoot
     * uses: one on each side of our hive.
     */
    static Pose nearestShootSpot(Pose here, RobotConfig.AllianceColor alliance) {
        PoseFactory f = PoseFactory.degrees();
        Pose near = f.of(57.56, 30.09, 90);
        Pose far = f.mirrorY(70.75).of(57.56, 30.09, 90);
        if (alliance == RobotConfig.AllianceColor.BLUE) {
            near = f.mirrorX(70.75).of(57.56, 30.09, 90);
            far = f.mirrorX(70.75).mirrorY(70.75).of(57.56, 30.09, 90);
        }
        return Math.hypot(here.x() - near.x(), here.y() - near.y())
                <= Math.hypot(here.x() - far.x(), here.y() - far.y()) ? near : far;
    }

    /** So that a wrong ball count, or a shooter that never gets ready, cannot hold the robot still for good. */
    private void giveUpIfNothingHappens() {
        double loopSeconds = loopTimer.seconds();
        loopTimer.reset();
        if (feeding) {
            feedingSeconds += loopSeconds;
        }
        double turned = Math.abs(turret.getCurrPos() - turretWasAtTicks) / Turret.ticksPerDegree();
        if (!shooting || turned > TURNING_DEGREES) {
            waitingTimer.reset();
            turretWasAtTicks = turret.getCurrPos();
        }
        if (isSurelyEmpty(feedingSeconds)) {
            storage.setAmt(0); // as the team's auto does once it has fed for long enough
        }
        if (hasWaitedTooLong(waitingTimer.seconds())) {
            cannotShoot = true;
        }
    }

    /** Fed to the launcher for this long, whatever was inside has gone. */
    static boolean isSurelyEmpty(double feedingSeconds) {
        return feedingSeconds > EMPTY_AFTER_FEEDING_SECONDS;
    }

    /** Wanting to shoot for this long without a ball going out. */
    static boolean hasWaitedTooLong(double waitingSeconds) {
        return waitingSeconds > GIVE_UP_WAITING_SECONDS;
    }

    /** Shoot only while A is held, with a ball inside, and not while Pedro is driving to another ball. */
    static boolean shouldShoot(boolean aHeld, int ballsInside, boolean drivingToBall) {
        return aHeld && ballsInside > 0 && !drivingToBall;
    }
}
