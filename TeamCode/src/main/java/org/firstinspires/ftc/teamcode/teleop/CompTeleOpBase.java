package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.avoidance.DodgeController;
import org.firstinspires.ftc.teamcode.robot.avoidance.PathGuard;
import org.firstinspires.ftc.teamcode.robot.avoidance.RobotAvoidance;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.fsd.CycleBrain;
import org.firstinspires.ftc.teamcode.robot.fsd.DriveAction;
import org.firstinspires.ftc.teamcode.robot.fsd.DriveLogger;
import org.firstinspires.ftc.teamcode.robot.fsd.FsdDriver;
import org.firstinspires.ftc.teamcode.robot.fsd.MatchClock;
import org.firstinspires.ftc.teamcode.robot.fsd.WorldState;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

import com.skeletonarmy.marrow.LynxUtil;
import com.qualcomm.hardware.lynx.LynxModule;

public abstract class CompTeleOpBase extends OpMode {
    private final RobotConfig.AllianceColor allianceColor;
    public static final double TURRET_DEADZONE_IN = 16;
    private static final double ALREADY_PARKED_INCHES = 1;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose redStart = poseFactory.of(41, 100, 270);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);
    private final Pose parkPtRed = poseFactory.of(10.3886, 97.2314, 0);
    private final Pose parkPtBlue = poseFactory.of(129.4924, 48.4383, 0);
    private Pose parkPt;
    private Configuration configuration = new Configuration(11.5, new Bounds(new Node2D(0,0), 141.5, 141.5));
    private BassPlanner planner;

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private Lights lights;
    private Storage storage;
    private ElapsedTime loopTimer = new ElapsedTime();
    private final DataStorage dataStorage = new DataStorage();
    private boolean lastTurretModeButton;
    private boolean lastManualTurretSetPowerWasZero = false;
    private boolean lastAllignToHiveButton = false;
    private boolean lastManualReZeroButton = false;
    private boolean manualTurret = false;
    private double manualHoldTarget;
    private int manualReLocPressedTimes = 0;
    private ElapsedTime manualRelocTimer = new ElapsedTime();
    private final Pose startPose = poseFactory.of(132.75, 133, 0);

    /** Which Bass drive the teleop started, so it can be re-planned when a robot blocks it. */
    private enum PathAction { NONE, PARK, BEST_SHOOT, RETURN }
    private RobotAvoidance avoidance;
    private PathAction pathAction = PathAction.NONE;
    /** Where the robot was standing when it moved out of another robot's way, to go back to. */
    private Pose returnPose;

    /** Self-driving: gamepad1 A holds the scripted cycle, dpad up holds the network. Any stick takes over. */
    private final MatchClock clock = new MatchClock();
    private MatchClock.Phase lastPhase = MatchClock.Phase.WAITING;
    /** Self-driving counts us parked this close to the park spot, and stops re-planning. */
    private static final double SELF_PARKED_IN = 4;
    private HiveVision hiveVision;
    private FsdDriver fsd;
    private boolean fsdWasDriving = false;


    protected CompTeleOpBase(RobotConfig.AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
    }

    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(
                hardwareMap, LynxModule.BulkCachingMode.AUTO
        );
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor);
        lights = new Lights(robot.light);
        storage = new Storage(robot, lights);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(
                dataStorage.hasPose() ? dataStorage.getPoseStoragePose() : startPose);
        drivetrain.follower.update();

        if (allianceColor == RobotConfig.AllianceColor.RED) {
            parkPt = parkPtRed;
        } else if (allianceColor == RobotConfig.AllianceColor.BLUE) {
            parkPt = parkPtBlue;
        }
        storage.setAmt(dataStorage.getStorageCount());
        planner = new BassPlanner(configuration);
        avoidance = new RobotAvoidance(hardwareMap, configuration);
        hiveVision = new HiveVision(robot);
        fsd = new FsdDriver(drivetrain, avoidance, new PathGuard(configuration).fieldStructureAreas(),
                allianceColor, getClass().getSimpleName());
        telemetry.addLine("Initialized");
        telemetry.addLine(avoidance.hasCamera() ? "Robot avoidance camera: " + (avoidance.isEnabled() ? "ON" : "OFF in config")
                : "Robot avoidance camera: OFF, " + avoidance.problem());
        telemetry.update();
    }

    @Override
    public void start() {
        turret.restartTimer();
        robot.limelight.start();
        loopTimer.reset();
        runtime.reset();
        clock.start(runtime.seconds());
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        Pose now = drivetrain.follower.pose();
        avoidance.update(now.x(), now.y(), now.heading(), runtime.seconds());
        updateGamepadReads();



        storage.readBeamBreaks();
        // Saved every loop, so a teleop that is stopped and started again carries on from here
        // and not from where auto ended.
        dataStorage.updatePoseStoragePose(drivetrain.follower.pose());
        dataStorage.updateStorageCount(storage.getAmt());

        if (turret.isZeroAGuess()) {
            telemetry.addLine("TURRET ZERO NOT FOUND: aim may be off, re-zero it by hand");
        }
        telemetry.addData("Match clock", clock.describe(runtime.seconds()));
        warnDriverOfPhase();
        //telemetry.addData("Turret pos", robot.turretServo.getPosition());
        telemetry.addData("Turret mode", manualTurret ? "MANUAL" : "AUTO");
        telemetry.addData("Flywheel target / actual", "%.1f / %.1f ticks/s",
                targetVelocity, launcher.getCurrVelocity());
        telemetry.addData("Avoidance", avoidance.isEnabled()
                ? String.format("ON, %d robot(s) mapped, %d sign(s) in view", avoidance.robots().size(), avoidance.lastFrameSightings())
                : (avoidance.hasCamera() ? "OFF in config" : "OFF, " + avoidance.problem()));
        telemetry.addData("Crashes", avoidance.crashCount() + ", last: " + avoidance.lastCrash());
        telemetry.addData("loop time", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        // init() may have failed part-way. Stop only what was built, so its error is the one shown.
        if (drivetrain != null) {
            drivetrain.stop();
            drivetrain.follower.stop();
        }
        if (trigger != null) {
            trigger.stopFiring();
        }
        if (intake != null) {
            intake.setIntakePower(0.0);
            intake.retractRamp();
        }
        if (launcher != null) {
            launcher.stopShooter();
        }
        if (turret != null) {
            turret.stopTurret();
        }
        if (avoidance != null) {
            avoidance.close();
        }
        if (fsd != null) {
            fsd.close();
        }
    }

    public static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
    public static double squareWithSign(double val) {
        return Math.signum(val) * val * val;
    }

    /** Plans a path around the field and any robots seen to the action's goal, and starts following it. */
    private void startPathAction(PathAction action) {
        avoidance.prepareForPlanning();
        pathAction = action;
        Pose here = drivetrain.follower.pose();
        if (action == PathAction.PARK) {
            drivetrain.followPath(drivetrain.bassToPath(here, parkPt, planner));
        } else if (action == PathAction.BEST_SHOOT) {
            drivetrain.drivetrainGoToBestShoot(here, allianceColor, planner);
        } else if (action == PathAction.RETURN) {
            // A dodge is one short straight step, so the way back is one too, keeping the heading.
            drivetrain.followPath(drivetrain.hop(here, returnPose.x(), returnPose.y()));
        }
    }

    private Pose goalOf(PathAction action, Pose here) {
        if (action == PathAction.PARK) {
            return parkPt;
        } else if (action == PathAction.BEST_SHOOT) {
            return drivetrain.bestShootTarget(here, allianceColor);
        }
        return returnPose;
    }

    /**
     * Runs while auto-park, best-shoot or a return is driving itself: dodges a robot coming at us,
     * then carries on to the same goal; re-plans if a robot stands on the path.
     */
    private void superviseAutomaticMove(Pose here) {
        Pose goal = goalOf(pathAction, here);
        // A return is a straight hop, not the last Bass path: there is no planned path to check.
        DodgeController.Action action = avoidance.step(here.x(), here.y(), here.heading(), goal.x(), goal.y(),
                pathAction == PathAction.RETURN ? null : drivetrain.getLastPlannedPoints(),
                drivetrain.follower.following(), runtime.seconds());
        switch (action) {
            case DODGE:
                hopToEscape(here);
                break;
            case REPLAN:
            case RESUME:
                startPathAction(pathAction);
                break;
            default:
                if (avoidance.isDodging()) {
                    telemetry.addLine("MOVING OUT OF THE WAY");
                } else if (!drivetrain.follower.following()) {
                    pathAction = PathAction.NONE; // arrived
                }
        }
    }

    /** Buzzes gamepad 1 as ENDGAME (two blips) and the self-driving park time (three) begin. */
    private void warnDriverOfPhase() {
        MatchClock.Phase phase = clock.phase(runtime.seconds());
        if (phase != lastPhase) {
            if (phase == MatchClock.Phase.ENDGAME) {
                gamepad1.rumbleBlips(2);
            } else if (phase == MatchClock.Phase.PARK) {
                gamepad1.rumbleBlips(3);
            }
            lastPhase = phase;
        }
    }

    /**
     * The last seconds of self-driving: plan a path to the park spot (around robots, dodging like
     * auto-park) and stay there. Nothing is intaken or shot on the way.
     */
    private DriveAction parkForTheEnd(Pose here) {
        double away = Math.hypot(here.x() - parkPt.x(), here.y() - parkPt.y());
        if (pathAction == PathAction.PARK) {
            superviseAutomaticMove(here);
        } else if (away > SELF_PARKED_IN) {
            avoidance.resetDodge();
            startPathAction(PathAction.PARK);
        }
        return new DriveAction(parkPt.x(), parkPt.y(), parkPt.heading(), false, false, false,
                away > SELF_PARKED_IN ? "parking for the end" : "parked");
    }

    /** One loop of the scripted cycle or the network. Going to shoot uses the planner and dodging. */
    private DriveAction selfDrive(boolean scripted, WorldState world, Pose here) {
        if (clock.phase(runtime.seconds()) == MatchClock.Phase.PARK) {
            return parkForTheEnd(here);
        }
        DriveAction step = scripted ? fsd.scripted(world, runtime.seconds()) : fsd.network(world);
        if (scripted && fsd.cyclePhase() == CycleBrain.Phase.GO_SHOOT) {
            if (pathAction != PathAction.BEST_SHOOT) {
                avoidance.resetDodge();
                startPathAction(PathAction.BEST_SHOOT);
            } else {
                superviseAutomaticMove(here);
            }
            return step;
        }
        pathAction = PathAction.NONE;
        fsd.execute(step, world);
        return step;
    }

    private void hopToEscape(Pose here) {
        double[] spot = avoidance.escapePoint();
        drivetrain.followPath(drivetrain.hop(here, spot[0], spot[1]));
    }

    private void updateGamepadReads() {
        //GAMEPAD1 CONTROLS
        // Deadband: a resting stick that reads 0.02 must not cancel an auto-park or best-shoot path.
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);
        boolean autoParkWasPressed = gamepad1.yWasPressed();
        boolean outtake = gamepad1.x;
        boolean intakeWanted = gamepad1.right_trigger > 0.1;
        boolean getFlowerSlowSpeed = gamepad1.left_trigger > 0.1;
        boolean manualRelocalizeWasPressed = gamepad1.bWasPressed();
        boolean goToBestShootPressed = gamepad1.rightBumperWasPressed();
        boolean allignToHivePressed = gamepad1.leftBumperWasPressed();


        //GAMEPAD 2 CONTROLS
        boolean overrideFlywheelRPM = gamepad2.left_trigger > 0.1;
        boolean fireRequestedFullSafety = gamepad2.right_trigger > 0.1;
        boolean fireWithLauncherSafety = gamepad2.b;
        boolean flowerButtonWasPressed = gamepad2.aWasPressed();
        boolean fireNoSafety = gamepad2.y;
        boolean triggerReverse = gamepad2.x;
        boolean turretModeButton = gamepad2.back;
        boolean manualReZero = gamepad2.left_bumper;
        boolean turretGoToZero = gamepad2.right_bumper;
        double ifManualTurretControlVal = -(gamepad2.left_stick_x) / 4;
        boolean scriptedHeld = gamepad1.a;
        boolean networkHeld = gamepad1.dpad_up && fsd.hasNetwork();
        if (getFlowerSlowSpeed) {
            axial = 0.2;
        }

        WorldState world = fsd.observe(clock.timeLeft(runtime.seconds()), storage.getAmt(),
                hiveVision.getHiveTipState(allianceColor), intake.commandedLower());
        DriveLogger.Mode driveMode = DriveLogger.Mode.IDLE;
        DriveAction selfDriveStep = null;
        Pose here = drivetrain.follower.pose();
        boolean alreadyParked = Math.hypot(here.x() - parkPt.x(), here.y() - parkPt.y()) < ALREADY_PARKED_INCHES;
        boolean driverMoving = axial != 0.0 || lateral != 0.0 || yaw != 0.0;
        boolean firingHeld = fireRequestedFullSafety || fireWithLauncherSafety || fireNoSafety;
        if (autoParkWasPressed && !alreadyParked) {
            avoidance.resetDodge();
            startPathAction(PathAction.PARK);
        } else if (goToBestShootPressed) {
            avoidance.resetDodge();
            startPathAction(PathAction.BEST_SHOOT);
        } else if (allignToHivePressed) {
            pathAction = PathAction.NONE;
            avoidance.resetDodge();
            drivetrain.drivetrainAllignToHive(drivetrain.follower.pose(), allianceColor);
        } else if (driverMoving) {
            pathAction = PathAction.NONE; // the driver took over
            avoidance.resetDodge();
            drivetrain.drive(axial, lateral, yaw);
            driveMode = DriveLogger.Mode.DRIVER;
        } else if (scriptedHeld || networkHeld) {
            DriveAction step = selfDrive(scriptedHeld, world, here);
            selfDriveStep = step;
            intakeWanted |= step.intake;
            fireRequestedFullSafety |= step.shoot;
            driveMode = scriptedHeld ? DriveLogger.Mode.SCRIPTED : DriveLogger.Mode.NETWORK;
        } else if (pathAction != PathAction.NONE) {
            superviseAutomaticMove(here);
        } else if (!drivetrain.follower.following()) {
            // Standing still. Get out of the way of a robot coming at us, then come back here.
            // Not while shooting: the driver is holding a fire button and wants the robot still.
            DodgeController.Action action = firingHeld ? DodgeController.Action.CONTINUE
                    : avoidance.step(here.x(), here.y(), here.heading(), Double.NaN, Double.NaN, null, false, runtime.seconds());
            if (action == DodgeController.Action.DODGE) {
                returnPose = here;
                pathAction = PathAction.RETURN;
                hopToEscape(here);
            } else {
                drivetrain.drive(0, 0, 0);
            }
        }
        if (overrideFlywheelRPM) {
            launcher.setLauncher(1320, ShooterConfig.pollenElementVelocity[2]);
        } else {
            launcher.setLauncher();
        }
        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor);
        double dist = Math.hypot(toHive[0], toHive[1]);
        if (manualTurret) {
            if (ifManualTurretControlVal == 0 && !lastManualTurretSetPowerWasZero) {
                manualHoldTarget = turret.getCurrPos();
            }
            if (manualReZero && !lastManualReZeroButton) {
                turret.manualReZero();
                manualHoldTarget = 0;
            }
            if (turretGoToZero) {
                manualHoldTarget = 0;
                turret.holdZero();
            } else {
                turret.manualSetPowerSafe(ifManualTurretControlVal, manualHoldTarget);
            }

            turret.updateTurretVals();
        } else if (dist > TURRET_DEADZONE_IN) {
            turret.updateTurret();
        } else if (dist <= TURRET_DEADZONE_IN) {
            turret.updateTurretVals();
            turret.stopTurret();
        }

        boolean feeding = false;
        if (triggerReverse || outtake) {
            // handled below: do not also send stop/fire this loop
        } else if (fireRequestedFullSafety) {
            feeding = trigger.fire(launcher.goodShooterConfig(), turret.goodTurretConfig());
        } else if (fireWithLauncherSafety) {
            feeding = trigger.fire(launcher.goodShooterConfig(), true);
        }
        else if (fireNoSafety) {
            feeding = trigger.fire(true, true);
        } else {
            trigger.stopFiring();
        }
        if (triggerReverse || outtake) {
            trigger.reverse(); // reverse wins over firing; one command per loop
        }

        if (trigger.triggerIsFiring()) {
            storage.resetAmt();
        }
        intake.updateFlowerIntake(flowerButtonWasPressed);
        if (selfDriveStep != null) { // the network or cycle chooses the ramp while it drives
            if (selfDriveStep.ramp) {
                intake.lowerRamp();
            } else {
                intake.retractRamp();
            }
        }
        intake.updateIntake(feeding, intakeWanted || fireRequestedFullSafety || fireNoSafety, outtake);

        boolean turretModePressed = turretModeButton && !lastTurretModeButton;
        lastManualTurretSetPowerWasZero = ifManualTurretControlVal == 0;
        lastManualReZeroButton = manualReZero;
        if (turretModePressed) {
            manualTurret = !manualTurret;
            if (manualTurret) {
                manualHoldTarget = turret.getCurrPos();
                turret.setManualTurret();
            } else {
                turret.setAutoTurret();
            }
        }

        if (manualRelocTimer.seconds() > 1.5) {
            manualReLocPressedTimes = 0;
        }

        if (manualRelocalizeWasPressed) {
            if (manualReLocPressedTimes == 0) {
                manualRelocTimer.reset();
            }
            manualReLocPressedTimes++;

            if (manualReLocPressedTimes >= 2) {
                drivetrain.manualRelocalize();
                lights.tempNewColor(Lights.LightColor.AZURE, 0.3);
                manualReLocPressedTimes = 0;
            }
        }

        lastTurretModeButton = turretModeButton;
        boolean selfDriving = driveMode == DriveLogger.Mode.SCRIPTED || driveMode == DriveLogger.Mode.NETWORK;
        if (fsdWasDriving && !selfDriving) {
            fsd.release();
            if (!driverMoving && pathAction == PathAction.NONE) {
                drivetrain.follower.stop(); // let go of the button: stop where we are
            }
        }
        fsdWasDriving = selfDriving;
        if (driveMode == DriveLogger.Mode.IDLE && intakeWanted) {
            driveMode = DriveLogger.Mode.DRIVER; // standing still but working the intake is still driving
        }
        fsd.record(runtime.seconds(), driveMode, world, axial, lateral, yaw, intakeWanted,
                fireRequestedFullSafety || fireWithLauncherSafety || fireNoSafety, intake.commandedLower());
        telemetry.addData("Self-driving", fsd.status());
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }
}
