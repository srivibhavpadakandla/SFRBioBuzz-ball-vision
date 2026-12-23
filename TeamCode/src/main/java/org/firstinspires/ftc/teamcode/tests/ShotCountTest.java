package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.helperClasses.ResultLog;
import org.firstinspires.ftc.teamcode.robot.helperClasses.Tally;

/**
 * Counts shots made and missed from the autos' shooting spot, with the battery voltage for each.
 * Put the robot on the spot shown, facing the way shown. X before PLAY switches alliance.
 * Right trigger: shoot, aimed and sped up the way the autos do it. A: that shot went in. B: it missed.
 * Run it once on a fresh battery and once on a used one.
 */
@TeleOp(name = "Shot Count Test", group = "Tests")
public class ShotCountTest extends OpMode {
    public static int NEEDED = 9;
    public static int OUT_OF = 10;

    private final RobotHardware robot = new RobotHardware();
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose redSpot = poses.of(56.8354, 28.2155, 90); // AutoBase's shootGardenSideInside
    private final Pose blueSpot = poses.of(141.5 - 56.8354, 141.5 - 28.2155, 270);
    private final Tally tally = new Tally();
    private RobotConfig.AllianceColor alliance = RobotConfig.AllianceColor.RED;
    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private ResultLog results;
    private double lowestVolts = Double.POSITIVE_INFINITY;

    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        results = new ResultLog("shots");
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            alliance = alliance == RobotConfig.AllianceColor.RED
                    ? RobotConfig.AllianceColor.BLUE : RobotConfig.AllianceColor.RED;
        }
        Pose spot = spot();
        telemetry.addData("alliance (X to switch)", alliance);
        telemetry.addData("put the robot's centre at", "x %.1f, y %.1f, facing %.0f degrees",
                spot.x(), spot.y(), Math.toDegrees(spot.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        drivetrain.follower.setPose(spot());
        turret.restartTimer();
        results.add("start", alliance + ", " + robot.voltageSensor.getVoltage() + " V");
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        gate.updateGate();
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), alliance);
        launcher.setLauncher();
        turret.updateTurret();

        boolean fireRequested = gamepad1.right_trigger > RobotConfig.TRIGGER_THRESHOLD;
        boolean feeding = false;
        if (fireRequested) {
            gate.open();
            feeding = gate.gateActuallyOpen() && trigger.fire(launcher.goodShooterConfig(), turret.goodTurretConfig());
        } else {
            gate.close();
            trigger.stopFiring();
        }
        intake.updateIntake(feeding, fireRequested, false);

        double volts = robot.voltageSensor.getVoltage();
        lowestVolts = Math.min(lowestVolts, volts);
        if (gamepad1.aWasPressed()) {
            mark(true, volts);
        } else if (gamepad1.bWasPressed()) {
            mark(false, volts);
        }

        telemetry.addLine("Right trigger: shoot.  A: it went in.  B: it missed.");
        telemetry.addData("shots made", tally.text(NEEDED, OUT_OF));
        telemetry.addData("battery", "%.2f V now, %.2f V lowest since the last shot marked", volts, lowestVolts);
        telemetry.addData("flywheel ready / turret ready", "%b / %b",
                launcher.goodShooterConfig(), turret.goodTurretConfig());
        telemetry.addData("results", results.getStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        trigger.stopFiring();
        gate.close();
        intake.setIntakePower(0.0);
        launcher.stopShooter();
        turret.stopTurret();
        results.add("total", tally.text(NEEDED, OUT_OF));
        results.close();
    }

    private Pose spot() {
        return alliance == RobotConfig.AllianceColor.RED ? redSpot : blueSpot;
    }

    private void mark(boolean made, double volts) {
        tally.add(made);
        results.add(made ? "made" : "missed", String.format("%.2f V now, %.2f V lowest", volts, lowestVolts));
        lowestVolts = volts;
    }
}
