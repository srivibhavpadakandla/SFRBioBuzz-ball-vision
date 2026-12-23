package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

/**
 * Version 1 on the simulated field: that it shoots at the side of our hive that is up. From the shooting spot on
 * the other side the Limelight sees no tags at all, as on the real field.
 */
public class HiveSideSimulationTest extends V1OnTheField {
    private static final double[][] FOUR_ON_THE_AUDIENCE_SIDE = {{100, 30}, {106, 30}, {112, 30}, {118, 30}};

    @Test
    public void goesToTheOtherSideWhenThereAreNoTagsToSeeFromHere() throws InterruptedException {
        start(75, 30, 0);
        putBalls(FOUR_ON_THE_AUDIENCE_SIDE);
        world.setFarSideUp(true); // the nearer shooting spot is on the audience side

        assertShootsWithoutAMiss(4, 40);
    }

    @Test
    public void goesOverToTheOtherSideOnceTheHiveHasTipped() throws InterruptedException {
        start(75, 30, 0);
        putBalls(new double[][] {{100, 30}, {106, 30}, {112, 30}, {118, 30}, {70, 70}, {70, 70}, {70, 70}, {70, 70}});
        for (int i = 4; i < 8; i++) {
            world.balls.get(i).where = V1SimWorld.Where.HIVE; // so it tips when the first four are in
        }
        world.setFarSideUp(false);

        assertShootsWithoutAMiss(8, 80);
    }

    @Test
    public void noticesTheTipWhileItTurnsToLookForMoreBalls() throws InterruptedException {
        start(75, 30, 0);
        putBalls(new double[][] {{100, 30}, {106, 30}, {112, 30}, {118, 30}, {70, 70}, {70, 70}, {70, 70}, {70, 70}});
        for (int i = 4; i < 8; i++) {
            world.balls.get(i).where = V1SimWorld.Where.HIVE;
        }
        world.setFarSideUp(false);
        assertTrue("the hive tips", sim.runUntil(() -> world.tips == 1, 40));
        world.balls.clear(); // so that it goes on turning

        assertTrue("it notices", sim.runUntil(() -> sim.shown("hive tipped").startsWith("PARK"), 6)); // the turret may have to unwind first
    }

    @Test
    public void staysAtTheSideThatIsUpOnBlue() throws InterruptedException {
        start(66, 111, 180, RobotConfig.AllianceColor.BLUE);
        putBalls(new double[][] {{41, 111}, {35, 111}, {29, 111}, {23, 111}});
        world.setFarSideUp(true); // where it is, as at the start of a match

        assertShootsWithoutAMiss(4, 30);
    }

    @Test
    public void shootsAnywayWhenTheLimelightNeverSeesATag() throws InterruptedException {
        sensors.limelightWorks = false;
        start(75, 30, 0);
        putBalls(FOUR_ON_THE_AUDIENCE_SIDE);

        assertTrue("it shoots all four", sim.runUntil(() -> world.shots == 4, 45));
    }

    private void assertShootsWithoutAMiss(int balls, double seconds) throws InterruptedException {
        assertTrue("it shoots " + balls, sim.runUntil(() -> world.shots == balls, seconds));
        sim.run(2); // they land, and it may shoot more
        assertEquals("and every one goes in", world.shots - world.count(V1SimWorld.Where.FLYING), world.scored);
    }
}
