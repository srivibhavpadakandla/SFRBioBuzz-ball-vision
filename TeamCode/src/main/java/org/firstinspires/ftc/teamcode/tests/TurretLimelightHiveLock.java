package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.RedHiveTags;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.List;

/**
 * Turret locks onto the RED HIVE with the Limelight 3A ("limelight" in the config) and its AprilTags.
 * Only tags 30-37 (the red HIVE) count; blue HIVE tags and everything else are ignored. Uses each red
 * tag's tx, corrected for the camera's 62.6 degree tilt on the turret, and turns slowly inside the
 * turret's cable-safe travel (Turret.travelLowTicks / travelHighTicks).
 * <p>After start the turret finds its zero with the hall sensor. Then hold A to lock on; let go and it
 * stops. With A held and no red tag for llHoldSeconds it sweeps end to end to find one.
 * <p>First run: hold A with a red tag just right of center. If the turret turns away, set
 * Turret.llDirection to -1 in Panels.
 * Needs the turret servos, encoder, hall sensor and the Limelight on an AprilTag pipeline.
 */
@Configurable
@TeleOp(name = "Turret Limelight Red Hive Lock", group = "Tests")
public class TurretLimelightHiveLock extends OpMode {
    public static int llPipeline = 0;           // the AprilTag pipeline HiveVision uses
    public static double llHoldSeconds = 0.5;   // keep going to the last target this long after losing the tags
    public static double llMaxFrameAgeMs = 150; // ignore older frames
    public static boolean llImageFlipped = false; // true if the Limelight is mounted upside down

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime sinceSeen = new ElapsedTime();
    private Turret turret;
    private double lastFrameTimestamp = Double.NaN;
    private boolean everSeen = false;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initLimelight(hardwareMap);
        robot.limelight.pipelineSwitch(llPipeline);
        robot.limelight.setPollRateHz(100);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        telemetry.addLine("Red HIVE lock (tags 30-37). Press start, wait for the zero, then hold A.");
    }

    @Override
    public void start() {
        robot.limelight.start();
        turret.restartTimer();
        sinceSeen.reset();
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
        double turn = Double.NaN;
        double frameAgeSeconds = 0;
        String tags = "";
        if (isNewFreshFrame(result)) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            turn = RedHiveTags.redHiveTurnDegrees(fiducials, Turret.llCameraPitchDegrees, llImageFlipped);
            tags = RedHiveTags.redTagIds(fiducials);
            frameAgeSeconds = (result.getCaptureLatency() + result.getTargetingLatency()
                    + result.getStaleness()) / 1000.0;
        }
        if (!Double.isNaN(turn)) {
            sinceSeen.reset();
            everSeen = true;
        }

        String status;
        if (!gamepad1.a) {
            turret.stopTurret();
            turret.clearLimelightTarget();
            status = "hold A to lock on";
        } else if (!Double.isNaN(turn) || (everSeen && sinceSeen.seconds() < llHoldSeconds)) {
            boolean locked = turret.aimWithLimelight(turn, frameAgeSeconds);
            status = turret.limelightTargetOutOfReach() ? "red hive is past the cable limit: waiting at the end"
                    : locked ? "LOCKED" : "turning";
        } else {
            turret.searchForTarget();
            status = "no red hive tag: searching";
        }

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
