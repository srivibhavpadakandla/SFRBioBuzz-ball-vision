package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

/**
 * Turret only, aimed by odometry: the Pinpoint says where the robot is, so the turret turns, slowly, to
 * face our HIVE. No camera. The drive motors are never powered: push the robot around by hand and the
 * turret should keep pointing at the hive. Stays inside the turret's cable-safe travel (Turret.travelLowTicks to travelHighTicks).
 * <p>The robot must start where the teleop starts (or carry its position over from an auto), or the
 * odometry, and so the aim, is wrong.
 * <p>In init: X blue, B red. After start the turret finds its zero with the hall sensor. Then hold A to
 * lock on; let go and it stops.
 * Needs the Pinpoint and the turret servos, encoder and hall sensor.
 */
@TeleOp(name = "Turret Hive Lock Test", group = "Tests")
public class TurretHiveLockTest extends OpMode {
    private final RobotHardware robot = new RobotHardware();
    private final DataStorage dataStorage = new DataStorage();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Turret turret;
    private RobotConfig.AllianceColor alliance = RobotConfig.AllianceColor.RED;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        new Drivetrain(hardwareMap); // only for Pedro's odometry; nothing here asks it to drive
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            alliance = RobotConfig.AllianceColor.BLUE;
        } else if (gamepad1.bWasPressed()) {
            alliance = RobotConfig.AllianceColor.RED;
        }
        telemetry.addData("alliance (X blue, B red)", alliance);
        telemetry.addData("start pose", dataStorage.hasPose() ? "from the auto" : "the teleop start spot");
    }

    @Override
    public void start() {
        Drivetrain.follower.setPose(startPose());
        turret.restartTimer();
    }

    @Override
    public void loop() {
        Follower follower = Drivetrain.follower;
        follower.update();
        if (turret.getTurretState() == Turret.TurretState.LOCALIZING) {
            turret.updateTurret(); // sweeps to the hall sensor and sets the zero, then stops
            telemetry.addLine("Finding the turret's zero...");
            telemetry.update();
            return;
        }

        Pose here = follower.pose();
        double headingDegrees = Math.toDegrees(here.heading());
        double[] toHive = Drivetrain.getPedroDistanceToHive(here, alliance);
        double target = Turret.ticksToward(toHive[0], toHive[1], headingDegrees);

        String status;
        if (gamepad1.a) {
            boolean locked = turret.aimAtTicks(target);
            status = !Turret.isReachable(target) ? "hive is past the cable limit: waiting at the end" : locked ? "LOCKED" : "turning";
        } else {
            turret.stopTurret();
            status = "hold A to lock on";
        }

        double tpd = Turret.ticksPerDegree();
        telemetry.addData("status", status);
        telemetry.addData("robot (x, y, heading)", "%.1f, %.1f, %.0f deg", here.x(), here.y(), headingDegrees);
        telemetry.addData("hive", "%.0f in away", Math.hypot(toHive[0], toHive[1]));
        telemetry.addData("turret / target (deg)", "%.1f / %.1f", turret.getCurrPos() / tpd, target / tpd);
        telemetry.addData("travel (deg)", "%.0f to %.0f", Turret.travelLowTicks() / tpd, Turret.travelHighTicks() / tpd);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.stopTurret();
        }
    }

    /** As CompTeleOpBase starts: where the auto left the robot, or the teleop's own start spot. */
    private Pose startPose() {
        return dataStorage.hasPose() ? dataStorage.getPoseStoragePose() : poseFactory.of(132.75, 133, 0);
    }
}
