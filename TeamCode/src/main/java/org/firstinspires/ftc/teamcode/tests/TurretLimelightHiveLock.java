package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.LimelightHiveLock;
import org.firstinspires.ftc.teamcode.robot.RedHiveTags;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.List;

/**
 * Turret locks onto the RED HIVE with the Limelight 3A ("limelight" in the config) and its AprilTags.
 * Only tags 30-37 (the red HIVE) count; blue HIVE tags and everything else are ignored. Uses each red
 * tag's tx, corrected for the camera's 62.6 degree tilt on the turret, and turns slowly inside the
 * turret's cable-safe travel (Turret.travelLowTicks / travelHighTicks).
 * <p>After start the turret finds its zero with the hall sensor. Then hold A to lock on; let go and it
 * stops. The turret keeps going to the last target while the tags are out of sight; once it has
 * stopped and still sees no red tag for LimelightHiveLock.holdSeconds it sweeps end to end to find one.
 * <p>First run: hold A with a red tag just right of center. If the turret turns away, set
 * Turret.llDirection to -1 in Panels (LimelightHiveLock.imageFlipped if the camera is upside down).
 * Needs the turret servos, encoder, hall sensor and the Limelight on an AprilTag pipeline.
 */
@Configurable
@TeleOp(name = "Turret Limelight Red Hive Lock", group = "Tests")
public class TurretLimelightHiveLock extends OpMode {
    public static int llPipeline = 0;           // the AprilTag pipeline HiveVision uses
    public static double llMaxFrameAgeMs = 150; // ignore older frames

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime clock = new ElapsedTime();
    private Turret turret;
    private LimelightHiveLock lock;
    private double lastFrameTimestamp = Double.NaN;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initLimelight(hardwareMap);
        robot.limelight.pipelineSwitch(llPipeline);
        robot.limelight.setPollRateHz(100);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        lock = new LimelightHiveLock(turret);
        telemetry.addLine("Red HIVE lock (tags 30-37). Press start, wait for the zero, then hold A.");
    }

    @Override
    public void start() {
        robot.limelight.start();
        turret.restartTimer();
        clock.reset();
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
        List<LLResultTypes.FiducialResult> newTags = null;
        double frameAgeSeconds = 0;
        if (isNewFreshFrame(result)) {
            newTags = result.getFiducialResults();
            frameAgeSeconds = (result.getCaptureLatency() + result.getTargetingLatency()
                    + result.getStaleness()) / 1000.0;
        }
        String tags = RedHiveTags.redTagIds(newTags);

        String status;
        if (!gamepad1.a) {
            turret.stopTurret();
            lock.reset();
            status = "hold A to lock on";
        } else {
            switch (lock.update(newTags, frameAgeSeconds, clock.seconds())) {
                case LOCKED:
                    status = "LOCKED";
                    break;
                case OUT_OF_REACH:
                    status = "red hive is past the cable limit: waiting at the end";
                    break;
                case SEARCHING:
                    status = "no red hive tag: searching";
                    break;
                default:
                    status = "turning";
            }
        }
        double turn = lock.getLastTurnDegrees();

        double tpd = Turret.ticksPerDegree();
        telemetry.addData("status", status);
        telemetry.addData("red tags seen", tags.isEmpty() ? "none" : tags);
        telemetry.addData("turn to hive (deg, right +)", Double.isNaN(turn) ? "-" : String.format("%.1f", turn));
        telemetry.addData("frame age (ms)", "%.0f", frameAgeSeconds * 1000);
        telemetry.addData("turret / target (deg)", "%.1f / %.1f", turret.getCurrPos() / tpd,
                turret.getLimelightTargetTicks() / tpd);
        telemetry.addData("travel (deg)", "%.0f to %.0f", Turret.travelLowTicks() / tpd, Turret.travelHighTicks() / tpd);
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

    /** A valid frame we have not used yet and not older than llMaxFrameAgeMs. */
    private boolean isNewFreshFrame(LLResult result) {
        if (result == null || !result.isValid() || result.getStaleness() > llMaxFrameAgeMs) {
            return false;
        }
        double stamp = result.getTimestamp();
        if (stamp == lastFrameTimestamp) {
            return false;
        }
        lastFrameTimestamp = stamp;
        return true;
    }
}
