package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

/** Which spot version 1 shoots from and which cell it aims at, for each tip state and alliance. */
public class V1VisionCollectShootMathTest {
    private static final PoseFactory P = PoseFactory.degrees();

    @Test
    public void redShootsFromTheSameSpotsAsTheTeamAuto() {
        Pose garden = V1VisionCollectShoot.spotForTip(RobotConfig.TipState.GARDEN, RobotConfig.AllianceColor.RED);
        Pose park = V1VisionCollectShoot.spotForTip(RobotConfig.TipState.PARK, RobotConfig.AllianceColor.RED);
        assertEquals(57.56, garden.x(), 1e-6);
        assertEquals(30.09, garden.y(), 1e-6);
        assertEquals(57.56, park.x(), 1e-6);
        assertEquals(2 * 70.75 - 30.09, park.y(), 1e-6);
    }

    @Test
    public void onBlueTheFieldIsTurnedRound() {
        Pose garden = V1VisionCollectShoot.spotForTip(RobotConfig.TipState.GARDEN_IDK, RobotConfig.AllianceColor.BLUE);
        Pose park = V1VisionCollectShoot.spotForTip(RobotConfig.TipState.PARK, RobotConfig.AllianceColor.BLUE);
        assertEquals(2 * 70.75 - 57.56, garden.x(), 1e-6);
        assertEquals("away from the audience", 2 * 70.75 - 30.09, garden.y(), 1e-6);
        assertEquals("facing the hive", Math.toRadians(270), garden.heading(), 1e-6);
        assertEquals(30.09, park.y(), 1e-6);
        assertEquals(Math.toRadians(90), park.heading(), 1e-6);
    }

    @Test
    public void aimsAtTheCellOnTheSideThatIsUp() {
        double[] redPark = V1VisionCollectShoot.cell(RobotConfig.TipState.PARK, RobotConfig.AllianceColor.RED);
        assertEquals(V1VisionCollectShoot.RED_HIVE_X, redPark[0], 1e-6);
        assertEquals(V1VisionCollectShoot.FAR_CELL_Y, redPark[1], 1e-6);
        double[] bluePark = V1VisionCollectShoot.cell(RobotConfig.TipState.PARK, RobotConfig.AllianceColor.BLUE);
        assertEquals(V1VisionCollectShoot.BLUE_HIVE_X, bluePark[0], 1e-6);
        assertEquals(V1VisionCollectShoot.AUDIENCE_CELL_Y, bluePark[1], 1e-6);
    }

    @Test
    public void usesTheNearerSideUntilTheTipIsKnown() {
        assertEquals(RobotConfig.TipState.GARDEN, V1VisionCollectShoot.nearerSide(P.of(57, 30, 90), RobotConfig.AllianceColor.RED));
        assertEquals(RobotConfig.TipState.PARK, V1VisionCollectShoot.nearerSide(P.of(57, 80, 90), RobotConfig.AllianceColor.RED));
        assertEquals(RobotConfig.TipState.PARK, V1VisionCollectShoot.nearerSide(P.of(84, 30, 90), RobotConfig.AllianceColor.BLUE));
    }
}
