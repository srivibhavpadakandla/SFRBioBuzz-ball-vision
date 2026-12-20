package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.List;

/**
 * Turret only: the Limelight finds our HIVE's AprilTags and the turret turns, slowly, until they are
 * straight ahead of it. Nothing else on the robot is set up or moved: no drive, intake or flywheel.
 * <p>In init: X blue, B red; Y says where the Limelight is (on the turret, or fixed to the chassis);
 * dpad left flips the turning direction if the turret turns away from the hive.
 * <p>After start the turret first finds its zero with the hall sensor, as in the teleop. Then hold A to
 * lock on; if no hive tag is seen it sweeps to find one. Let go and the turret stops. Telemetry shows the tags seen, how far off it is and LOCKED.
 * Needs the turret servos, turret encoder, turret hall sensor and the "limelight".
 */
@TeleOp(name = "Turret Hive Lock Test", group = "Tests")
public class TurretHiveLockTest extends OpMode {
    // Slow on purpose. Turret.java's own gains are left alone; these are only for this test.
    public static double LOCK_KP = 0.0006;        // power per tick of error
    public static double LOCK_KS = 0.08;          // enough power to get the turret moving
    public static double MAX_LOCK_POWER = 0.3;
    public static double LOCKED_DEGREES = 1.5;     // telemetry says LOCKED inside this
    public static double TOLERANCE_TICKS = 15;
    public static double CAMERA_YAW_DEGREES = 0;   // chassis mount only: how far left of straight ahead it points
    static final double TICKS_PER_DEGREE = RobotConfig.TURRET_TICKS_PER_REV / 360.0;
    // The turret only turns about 270 degrees, not a full circle. RobotConfig's limits allow ~360, so this
    // test keeps to its own window: from RobotConfig's low end, TRAVEL_DEGREES to the left.
    public static double TRAVEL_DEGREES = 270;
    // Searching: if no hive tag has been seen for LOST_SECONDS, the turret sweeps slowly end to end
    // until it sees one. Only when the Limelight is on the turret; on the chassis turning can't help.
    public static double LOST_SECONDS = 0.5;
    public static double SEARCH_POWER = 0.15;
    public static double LOW_LIMIT_TICKS = RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;

    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private RobotConfig.AllianceColor alliance = RobotConfig.AllianceColor.RED;
    private boolean cameraOnTurret = false;
    private int direction = 1;
    private double targetTicks = Double.NaN;
    private long lastResultMs = -1;
    private double lastSeenS = Double.NEGATIVE_INFINITY;
    private int searchDirection = 1;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initLimelight(hardwareMap);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        robot.limelight.pipelineSwitch(0); // the AprilTag pipeline HiveVision uses
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            alliance = RobotConfig.AllianceColor.BLUE;
        } else if (gamepad1.bWasPressed()) {
            alliance = RobotConfig.AllianceColor.RED;
        }
        if (gamepad1.yWasPressed()) {
            cameraOnTurret = !cameraOnTurret;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            direction = -direction;
        }
        telemetry.addData("alliance (X blue, B red)", alliance);
        telemetry.addData("Limelight is on (Y)", cameraOnTurret ? "the TURRET" : "the CHASSIS");
        telemetry.addData("turning direction (dpad left)", direction);
    }

    @Override
    public void start() {
        robot.limelight.start();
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
        turret.updateTurretVals(); // reads the encoder; sends no power
        double here = turret.getCurrPos();
        double tx = hiveTx();
        if (!Double.isNaN(tx)) {
            targetTicks = targetTicks(tx, here, cameraOnTurret, direction);
            lastSeenS = getRuntime();
        }
        boolean lost = getRuntime() - lastSeenS > LOST_SECONDS;

        boolean searching = gamepad1.a && lost && cameraOnTurret;
        boolean locking = gamepad1.a && !searching && !Double.isNaN(targetTicks);
        double low = LOW_LIMIT_TICKS;
        double high = LOW_LIMIT_TICKS + TRAVEL_DEGREES * TICKS_PER_DEGREE;
        double aim = Double.isNaN(targetTicks) ? Double.NaN : reachable(targetTicks, low, high);
        boolean outOfReach = !Double.isNaN(aim) && Math.abs(aim - targetTicks) > TOLERANCE_TICKS
                && Math.abs(Math.abs(aim - targetTicks) - RobotConfig.TURRET_TICKS_PER_REV) > TOLERANCE_TICKS;
        double power = 0;
        if (searching) {
            searchDirection = sweepDirection(here, low, high, searchDirection);
            power = SEARCH_POWER * searchDirection;
        } else if (locking) {
            power = lockPower(aim - here);
        }
        if ((power > 0 && here >= high) || (power < 0 && here <= low)) {
            power = 0; // at the end of the 270 degree travel
        }
        if (power == 0) {
            turret.stopTurret();
        } else {
            turret.manualSetPowerSafe(power, here); // stops at the turret's travel limits
        }

        telemetry.addData("hive tags", Double.isNaN(tx) ? "none seen" : String.format("tx %.1f deg", tx));
        telemetry.addData("status", !gamepad1.a ? "hold A to lock on"
                : searching ? "no hive tag: sweeping to find one"
                : Double.isNaN(targetTicks) ? "no hive seen yet (Limelight on chassis: turn the robot)"
                : outOfReach ? "hive is outside the 270 deg travel: waiting at the limit"
                : !Double.isNaN(tx) && Math.abs(tx) < LOCKED_DEGREES ? "LOCKED" : "turning");
        telemetry.addData("turret / aim ticks", "%.0f / %.0f", here, aim);
        telemetry.addData("travel (deg)", "%.0f to %.0f", low / TICKS_PER_DEGREE, high / TICKS_PER_DEGREE);
        telemetry.addData("power", "%.2f", power);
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

    /** Average angle to our HIVE's tags in a new Limelight result (right is positive), or NaN. */
    private double hiveTx() {
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return Double.NaN;
        }
        long stamp = result.getControlHubTimeStamp();
        if (stamp == lastResultMs) {
            return Double.NaN; // already acted on this frame
        }
        lastResultMs = stamp;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        double sum = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (isOurHiveTag(tag.getFiducialId(), alliance)) {
                sum += tag.getTargetXDegrees();
                n++;
            }
        }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** HiveVision's tag numbers: red HIVE 30-37, blue HIVE 38-45. */
    static boolean isOurHiveTag(int id, RobotConfig.AllianceColor alliance) {
        return alliance == RobotConfig.AllianceColor.RED ? id >= 30 && id <= 37 : id >= 38 && id <= 45;
    }

    /**
     * Where the turret should be, in ticks. Turret ticks grow turning left (counter-clockwise) and tx
     * grows to the right. On the turret the camera turns with it, so the error is added to where it is
     * now; on the chassis tx is the hive's angle from straight ahead, the turret's zero.
     */
    static double targetTicks(double tx, double turretTicks, boolean cameraOnTurret, int direction) {
        double leftDegrees = -tx * direction;
        if (cameraOnTurret) {
            return turretTicks + leftDegrees * TICKS_PER_DEGREE;
        }
        return (leftDegrees + CAMERA_YAW_DEGREES) * TICKS_PER_DEGREE;
    }

    /**
     * The same direction inside the turret's travel: a full turn either way if that lands inside,
     * otherwise the nearest end, so the turret waits at the limit instead of fighting the hard stop.
     */
    static double reachable(double target, double low, double high) {
        for (double t : new double[] {target, target - RobotConfig.TURRET_TICKS_PER_REV,
                target + RobotConfig.TURRET_TICKS_PER_REV}) {
            if (t >= low && t <= high) {
                return t;
            }
        }
        return Range.clip(target, low, high);
    }

    /** Keeps sweeping the same way until an end of the travel, then turns back. */
    static int sweepDirection(double here, double low, double high, int direction) {
        if (here >= high) {
            return -1;
        }
        if (here <= low) {
            return 1;
        }
        return direction;
    }

    static double lockPower(double errorTicks) {
        if (Math.abs(errorTicks) < TOLERANCE_TICKS) {
            return 0;
        }
        return Range.clip(LOCK_KP * errorTicks + LOCK_KS * Math.signum(errorTicks), -MAX_LOCK_POWER, MAX_LOCK_POWER);
    }
}
