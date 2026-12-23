package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.HiveAim;
import org.firstinspires.ftc.teamcode.robot.HiveTip;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.List;

/**
 * VERSION 1: both cameras. Hold A and the robot plays a simple cycle on its own:
 * <ol>
 * <li>the Logitech (facing the floor) finds pollen, Pedro drives over it and the intake takes it in;</li>
 * <li>once it holds 4 (or has some and finds no more pollen to drive straight at) it drives to the shooting spot on
 * the side of our hive that is tipped up;</li>
 * <li>the Limelight on the turret locks the turret onto our hive's tags, the flywheel is set from the
 * distance, and it shoots until empty; then back to 1.</li>
 * </ol>
 * The turret aims from the odometry whenever the Limelight cannot see our hive, which also brings the hive
 * back into its view, and on the way to the shooting spot. Which side is up comes from our hive's tags (HiveTip):
 * until the Limelight has seen them the robot uses the nearer spot, and if there are none to see from there it goes
 * to the other one. It shoots only while it sees that the side is up, unless there are no tags to see from either side.
 * Let go of A, or move a stick, to take over.
 * In init, press X for blue or B for red. Start where the teleop starts, or straight after an auto.
 * Needs everything Ball Collect And Shoot Test needs, plus the "limelight" on its AprilTag pipeline.
 */
@Configurable
@TeleOp(name = "V1 Vision Collect And Shoot", group = "V1")
public class V1VisionCollectShoot extends BallCollectAndShootTest {
    public static int llPipeline = 0;           // the AprilTag pipeline HiveVision uses
    public static double llMaxFrameAgeMs = 150; // ignore older frames

    private static final double MIDDLE = 70.75; // of the field, both ways
    // The two cells of each hive (Drivetrain.getPedroDistanceToHive).
    static final double RED_HIVE_X = 59.556;
    static final double BLUE_HIVE_X = 85.2165;
    static final double AUDIENCE_CELL_Y = 53.8399;
    static final double FAR_CELL_Y = 80.7589;
    // This near the shooting spot, with the turret this near to straight at the hive, the raised side's tags are in view.
    private static final double AT_SPOT_INCHES = 4;
    private static final double HIVE_IN_VIEW_DEGREES = 20;

    private final ElapsedTime clock = new ElapsedTime();
    private HiveAim hiveAim;
    private HiveTip hiveTip;
    private double lastFrameTimestamp = Double.NaN;

    @Override
    public void init() {
        super.init();
        robot.initLimelight(hardwareMap);
        robot.limelight.pipelineSwitch(llPipeline);
        robot.limelight.setPollRateHz(100);
    }

    @Override
    public void start() {
        super.start();
        robot.limelight.start();
        hiveAim = new HiveAim(turret, allianceColor); // the alliance is chosen in init
        hiveTip = new HiveTip(allianceColor);
        clock.reset();
    }

    @Override
    public void loop() {
        super.loop();
        if (hiveAim != null) {
            RobotConfig.TipState tip = hiveTip.get();
            telemetry.addData("turret aims by", hiveAim.getSource() == HiveAim.Source.LIMELIGHT
                    ? "LIMELIGHT (our hive's tags)" : "odometry (no tag in view)");
            telemetry.addData("hive tipped", tip == null ? "not seen yet (using the nearer spot)"
                    : hiveTip.isBlind() ? tip + " (a guess: no tags to see from either side)" : tip);
            telemetry.addData("hive tag height (50 up, 35 down)", "%.0f in", hiveTip.getTagHeight());
        }
    }

    @Override
    public void stop() {
        super.stop();
        if (robot.limelight != null) {
            robot.limelight.stop();
        }
    }

    /** Limelight lock on our hive while it sees the tags, odometry otherwise and on the way to the shooting spot. */
    @Override
    protected void aimTurret(Pose from, boolean onTheWay) {
        if (hiveAim == null || turret.getTurretState() == Turret.TurretState.LOCALIZING) {
            super.aimTurret(from, onTheWay); // finds the turret's zero first
            return;
        }
        LLResult result = robot.limelight.getLatestResult();
        List<LLResultTypes.FiducialResult> tags = null;
        double frameAgeSeconds = 0;
        if (isNewFreshFrame(result)) {
            tags = result.getFiducialResults();
            frameAgeSeconds = (result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness()) / 1000.0;
            hiveTip.read(tags, poses.at(System.nanoTime() / 1e9 - frameAgeSeconds), clock.seconds());
        }
        RobotConfig.TipState side = sideUp(from);
        double[] cell = cell(side, allianceColor);
        double odometryTicks = Turret.ticksToward(cell[0] - from.x(), cell[1] - from.y(), Math.toDegrees(from.heading()));
        boolean isAimed = false;
        if (onTheWay) {
            hiveAim.turnAhead(odometryTicks);
        } else {
            isAimed = hiveAim.update(tags, frameAgeSeconds, odometryTicks, clock.seconds());
        }
        Pose spot = spotForTip(side, allianceColor);
        boolean isAtSpot = !onTheWay && Math.hypot(from.x() - spot.x(), from.y() - spot.y()) < AT_SPOT_INCHES;
        double offDegrees = Math.IEEEremainder((turret.getCurrPos() - odometryTicks) / Turret.ticksPerDegree(), 360);
        hiveTip.look(side, isAtSpot && Math.abs(offDegrees) < HIVE_IN_VIEW_DEGREES, clock.seconds());
        turretOnTarget = isAimed && (hiveTip.isSeenUp(side, clock.seconds()) || hiveTip.isBlind());
    }

    @Override
    protected Pose shootSpot(Pose here) {
        return spotForTip(sideUp(here), allianceColor);
    }

    /** The side of our hive that is up; the nearer one until that is known. */
    private RobotConfig.TipState sideUp(Pose here) {
        RobotConfig.TipState tip = hiveTip == null ? null : hiveTip.get();
        return tip == null ? nearerSide(here, allianceColor) : tip;
    }

    static RobotConfig.TipState nearerSide(Pose here, RobotConfig.AllianceColor alliance) {
        boolean isParkNearer = here.y() > MIDDLE == HiveTip.isFarSide(RobotConfig.TipState.PARK, alliance);
        return isParkNearer ? RobotConfig.TipState.PARK : RobotConfig.TipState.GARDEN;
    }

    /** AutoBase: PARK shoots from shootNotGardenSideInside, GARDEN from shootGardenSideInside. */
    static Pose spotForTip(RobotConfig.TipState tip, RobotConfig.AllianceColor alliance) {
        PoseFactory f = PoseFactory.degrees();
        if (alliance == RobotConfig.AllianceColor.BLUE) {
            f = f.mirrorX(MIDDLE);
        }
        if (HiveTip.isFarSide(tip, alliance)) {
            f = f.mirrorY(MIDDLE);
        }
        return f.of(57.56, 30.09, 90);
    }

    /** {x, y} of the cell of our hive to aim at. */
    static double[] cell(RobotConfig.TipState side, RobotConfig.AllianceColor alliance) {
        return new double[] {alliance == RobotConfig.AllianceColor.RED ? RED_HIVE_X : BLUE_HIVE_X,
                HiveTip.isFarSide(side, alliance) ? FAR_CELL_Y : AUDIENCE_CELL_Y};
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
