package org.firstinspires.ftc.teamcode.tests;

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
import org.firstinspires.ftc.teamcode.teleop.CompTeleOpBase;

/**
 * Element Vision Test, plus shooting. Hold A: the robot finds a ball and picks it up as in that test, and
 * once a ball is inside it stands still and shoots at the hive. Let go of A and all of that stops.
 * If the flywheel or turret is not ready within a few seconds it stops trying until A is let go.
 * Like the teleop, it leaves the pollen gate alone.
 * The shooting is the team's own, called the way CompTeleOpBase calls it: the turret aims and the flywheel
 * speed is set from how far the hive is, worked out from where Pedro says the robot is. So the robot has to
 * start where the teleop starts, or carry its position over from an auto. As in the teleop, the flywheel
 * spins and the turret moves from the moment start is pressed.
 * In init, press X for blue or B for red.
 * Needs everything the competition teleop needs, plus the "logitech" webcam.
 */
@TeleOp(name = "Ball Collect And Shoot Test", group = "Tests")
public class BallCollectAndShootTest extends ElementVisionTest {
    static final double EMPTY_AFTER_FEEDING_SECONDS = 2; // the team's auto takes 1.7 to shoot four
    static final double GIVE_UP_WAITING_SECONDS = 4; // for the flywheel and turret

    private final DataStorage dataStorage = new DataStorage();
    private RobotConfig.AllianceColor allianceColor = RobotConfig.AllianceColor.RED;
    private Trigger trigger;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private Storage storage;
    private final ElapsedTime feedingTimer = new ElapsedTime();
    private final ElapsedTime waitingTimer = new ElapsedTime();
    private boolean shooting = false;
    private boolean feeding = false;
    private boolean cannotShoot = false; // until A is let go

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

    /** As CompTeleOpBase starts: where the auto left the robot, or the teleop's own start spot. */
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
        return shooting ? "shooting at the hive" : null;
    }

    @Override
    protected boolean isFeeding() {
        return feeding;
    }

    /** The same calls, in the same order, as CompTeleOpBase makes every loop. */
    private void updateShooter(Follower follower) {
        shooterConfig.calculateShootingConfig(follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        storage.readBeamBreaks();
        launcher.setLauncher();
        double[] toHive = Drivetrain.getPedroDistanceToHive(follower.pose(), allianceColor);
        if (Math.hypot(toHive[0], toHive[1]) > CompTeleOpBase.TURRET_DEADZONE_IN) {
            turret.updateTurret();
        } else {
            turret.updateTurretVals();
            turret.stopTurret();
        }

        cannotShoot = cannotShoot && gamepad1.a;
        shooting = !cannotShoot && shouldShoot(gamepad1.a, storage.getAmt(), follower.isBusy());
        feeding = false;
        if (shooting) {
            feeding = trigger.fire(launcher.goodShooterConfig(), turret.goodTurretConfig());
        } else {
            trigger.stopFiring();
        }
        giveUpIfNothingHappens();
    }

    /** So that a wrong ball count, or a shooter that never gets ready, cannot hold the robot still for good. */
    private void giveUpIfNothingHappens() {
        if (!feeding) {
            feedingTimer.reset();
        }
        if (!shooting || feeding) {
            waitingTimer.reset();
        }
        if (isSurelyEmpty(feedingTimer.seconds())) {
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

    /** Wanting to shoot for this long without the flywheel and turret both being ready. */
    static boolean hasWaitedTooLong(double waitingSeconds) {
        return waitingSeconds > GIVE_UP_WAITING_SECONDS;
    }

    /** Shoot only while A is held, with a ball inside, and not while Pedro is driving to another ball. */
    static boolean shouldShoot(boolean aHeld, int ballsInside, boolean drivingToBall) {
        return aHeld && ballsInside > 0 && !drivingToBall;
    }
}
