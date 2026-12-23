package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.firstinspires.ftc.teamcode.robot.HiveTip;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

/** What HiveTip makes of pictures from all round the hive, whichever way the Limelight looks. */
public class HiveTipFromAnywhereTest {
    private static final double AS_FAR_AS_IT_SEES = 45;
    private static final int PICTURES = 4; // it trusts three that say the same
    private final V1SimSensors sensors = new V1SimSensors();
    private final SimHardwareMap hardwareMap = new SimHardwareMap();
    private final V1SimWorld world;
    private int right;
    private int wrong;
    private int unsure;
    private String where = "";

    public HiveTipFromAnywhereTest() {
        sensors.register(hardwareMap);
        world = new V1SimWorld(new V1SimDrivetrain(PickupSimulation.drivetrainConfig()), sensors, 1);
        world.balls.clear();
    }

    @Test
    public void neverTakesTheLoweredSideForTheRaisedOne() {
        lookFromEverywhere(0, 0);

        assertEquals("times wrong, as at" + where, 0, wrong);
        assertTrue("and it nearly always knows: " + right + " times, not " + unsure, right > 5 * unsure);
    }

    @Test
    public void norWhenTheRobotIsAnInchFromWhereItThinksItIs() {
        lookFromEverywhere(1, 0);
        lookFromEverywhere(0, 1);

        assertEquals("times wrong, as at" + where, 0, wrong);
    }

    private void lookFromEverywhere(double offX, double offY) {
        for (RobotConfig.AllianceColor alliance : RobotConfig.AllianceColor.values()) {
            world.alliance = alliance;
            double hiveX = alliance == RobotConfig.AllianceColor.RED ? V1VisionCollectShoot.RED_HIVE_X : V1VisionCollectShoot.BLUE_HIVE_X;
            for (int i = 0; i < 2; i++) {
                world.setFarSideUp(i == 0);
                for (double x = 12; x <= 132; x += 7) {
                    for (double y = 12; y <= 132; y += 7) {
                        for (int degrees = 5; degrees < 360 && Math.hypot(x - hiveX, y - 70.75) < AS_FAR_AS_IT_SEES; degrees += 18) {
                            look(PoseFactory.degrees().of(x, y, degrees), offX, offY);
                        }
                    }
                }
            }
        }
    }

    private void look(Pose robot, double offX, double offY) {
        if (V1SimWorld.hitsStructure(robot.x(), robot.y(), robot.heading())) {
            return;
        }
        HiveTip tip = new HiveTip(world.alliance);
        MotionVector place = new MotionVector(robot.x(), robot.y(), robot.heading());
        Pose thinks = PoseFactory.radians().of(robot.x() + offX, robot.y() + offY, robot.heading());
        LLResult picture = null;
        for (int i = 0; i < PICTURES; i++) {
            sensors.update(0.05, place, world); // takes one,
            sensors.update(0.05, place, world); // and here it is
            picture = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT).getLatestResult();
            tip.read(picture.getFiducialResults(), thinks, i * 0.1);
        }
        if (picture.getFiducialResults().isEmpty()) {
            return;
        }
        if (tip.get() == null) {
            unsure++;
        } else if (HiveTip.isFarSide(tip.get(), world.alliance) == world.isFarSideUp()) {
            right++;
        } else {
            wrong++;
            where += wrong > 5 ? "" : String.format(" (%.0f, %.0f, %.0f)", robot.x(), robot.y(), Math.toDegrees(robot.heading()));
        }
    }
}
