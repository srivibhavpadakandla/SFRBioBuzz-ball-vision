package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.ArrayList;
import java.util.List;

/**
 * Turret only: the Limelight finds a HIVE's AprilTags and the turret turns, slowly, to face them. If it
 * sees no tag it sweeps across its 270 degree travel to find one. Nothing else moves: no drive, intake
 * or flywheel. The aiming itself is in Turret (aimWithLimelight, searchForTarget).
 * <p>In init: dpad down ANY hive, X blue, B red; Y says where the Limelight is (on the turret, or fixed
 * to the chassis); dpad left flips the turning direction if the turret turns away from the hive.
 * <p>After start the turret finds its zero with the hall sensor. Then hold A to lock on; let go and it
 * stops. Telemetry shows every tag the Limelight sees, so you can tell a missed tag from a filtered one.
 */
@TeleOp(name = "Turret Hive Lock Test", group = "Tests")
public class TurretHiveLockTest extends OpMode {
    public static int PIPELINE = 0;              // the AprilTag pipeline HiveVision uses
    public static double LOST_SECONDS = 0.7;     // no hive tag for this long: start searching
    public static double STALE_MS = 250;         // ignore Limelight results older than this

    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    /** null means any hive. */
    private RobotConfig.AllianceColor alliance = null;
    private boolean cameraOnTurret = true;
    private long lastFrameStamp = -1;
    private double lastSeenS = Double.NEGATIVE_INFINITY;
    private double lastTx = Double.NaN;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initLimelight(hardwareMap);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        robot.limelight.pipelineSwitch(PIPELINE);
        robot.limelight.start(); // start now so you can check the tags during init
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            alliance = RobotConfig.AllianceColor.BLUE;
        } else if (gamepad1.bWasPressed()) {
            alliance = RobotConfig.AllianceColor.RED;
        } else if (gamepad1.dpadDownWasPressed()) {
            alliance = null;
        }
        if (gamepad1.yWasPressed()) {
            cameraOnTurret = !cameraOnTurret;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            Turret.llDirection = -Turret.llDirection;
        }
        telemetry.addData("hive (dpad down any, X blue, B red)", alliance == null ? "ANY" : alliance);
        telemetry.addData("Limelight is on (Y)", cameraOnTurret ? "the TURRET" : "the CHASSIS");
        telemetry.addData("turning direction (dpad left)", Turret.llDirection);
        showLimelight(robot.limelight.getLatestResult());
        telemetry.update();
    }

    @Override
    public void start() {
        turret.restartTimer();
    }

    @Override
    public void loop() {
        if (turret.getTurretState() == Turret.TurretState.LOCALIZING) {
            turret.updateTurret(); // sweeps to the hall sensor and sets the zero, then stops
            telemetry.addLine("Finding the turret's zero...");
            telemetry.update();
            return;
        }

        LLResult result = robot.limelight.getLatestResult();
        double newTx = newHiveTx(result); // NaN unless this is a new frame with a hive tag
        if (!Double.isNaN(newTx)) {
            lastTx = newTx;
            lastSeenS = getRuntime();
        }
        boolean seen = getRuntime() - lastSeenS < LOST_SECONDS;

        String status;
        if (!gamepad1.a) {
            turret.stopTurret();
            status = "hold A to lock on";
        } else if (seen) {
            boolean locked = turret.aimWithLimelight(newTx, cameraOnTurret);
            status = turret.limelightTargetOutOfReach() ? "hive is outside the 270 deg travel: waiting at the end"
                    : locked ? "LOCKED" : "turning";
        } else if (cameraOnTurret) {
            turret.searchForTarget();
            status = "no hive tag: sweeping to find one";
        } else {
            turret.stopTurret();
            status = "no hive tag (Limelight on the chassis: turn the robot)";
        }

        double tpd = Turret.ticksPerDegree();
        telemetry.addData("status", status);
        telemetry.addData("hive tx", seen ? String.format("%.1f deg (%.1f s ago)", lastTx, getRuntime() - lastSeenS)
                : "not seen");
        telemetry.addData("turret / target (deg)", "%.1f / %.1f",
                turret.getCurrPos() / tpd, turret.getLimelightTargetTicks() / tpd);
        telemetry.addData("travel (deg)", "%.0f to %.0f", Turret.travelLowTicks() / tpd, Turret.travelHighTicks() / tpd);
        showLimelight(result);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.stopTurret();
        }
        if (robot.limelight != null) {
            robot.limelight.stop();
        }
    }

    /** Average tx of the hive tags in a NEW, fresh frame, or NaN. */
    private double newHiveTx(LLResult result) {
        if (result == null || !result.isValid() || result.getStaleness() > STALE_MS) {
            return Double.NaN;
        }
        long stamp = result.getControlHubTimeStamp();
        if (stamp == lastFrameStamp) {
            return Double.NaN; // same frame as last loop: the turret has moved since, so don't reuse it
        }
        lastFrameStamp = stamp;
        double sum = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (isHiveTag(tag.getFiducialId(), alliance)) {
                sum += tag.getTargetXDegrees();
                n++;
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** What the Limelight sees, before any filtering. */
    private void showLimelight(LLResult result) {
        if (result == null) {
            telemetry.addData("Limelight", "no result (is it plugged in and named \"%s\"?)", RobotConfig.LIMELIGHT);
            return;
        }
        List<Integer> ids = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            ids.add(tag.getFiducialId());
        }
        telemetry.addData("Limelight", "pipeline %d (%s), valid %b, %d ms old",
                result.getPipelineIndex(), result.getPipelineType(), result.isValid(), result.getStaleness());
        telemetry.addData("tags seen", ids.isEmpty() ? "none" : ids.toString());
    }

    /** HiveVision's tag numbers: red HIVE 30-37, blue HIVE 38-45. A null alliance takes either. */
    static boolean isHiveTag(int id, RobotConfig.AllianceColor alliance) {
        boolean red = id >= 30 && id <= 37;
        boolean blue = id >= 38 && id <= 45;
        if (alliance == null) {
            return red || blue;
        }
        return alliance == RobotConfig.AllianceColor.RED ? red : blue;
    }
}
