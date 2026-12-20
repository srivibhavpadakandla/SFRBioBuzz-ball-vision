package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

public class TurretHiveLockTestMathTest {
    private static final double PER_DEG = TurretHiveLockTest.TICKS_PER_DEGREE;

    @Test
    public void onlyOurHiveTagsCount() {
        assertTrue(TurretHiveLockTest.isOurHiveTag(30, RobotConfig.AllianceColor.RED));
        assertTrue(TurretHiveLockTest.isOurHiveTag(37, RobotConfig.AllianceColor.RED));
        assertFalse(TurretHiveLockTest.isOurHiveTag(38, RobotConfig.AllianceColor.RED));
        assertTrue(TurretHiveLockTest.isOurHiveTag(45, RobotConfig.AllianceColor.BLUE));
        assertFalse(TurretHiveLockTest.isOurHiveTag(20, RobotConfig.AllianceColor.BLUE));
    }

    @Test
    public void hiveToTheRightTurnsTheTurretRight() {
        // On the turret: 10 degrees right of the camera means 10 degrees fewer ticks than now.
        assertEquals(1000 - 10 * PER_DEG, TurretHiveLockTest.targetTicks(10, 1000, true, 1), 1e-6);
        // On the chassis: the hive's angle from straight ahead, whatever the turret is doing now.
        assertEquals(-10 * PER_DEG, TurretHiveLockTest.targetTicks(10, 1000, false, 1), 1e-6);
        // Flipped direction turns the other way.
        assertEquals(1000 + 10 * PER_DEG, TurretHiveLockTest.targetTicks(10, 1000, true, -1), 1e-6);
    }

    @Test
    public void powerIsSlowAndStopsWhenOnTarget() {
        assertEquals(0, TurretHiveLockTest.lockPower(5), 0);
        assertEquals(TurretHiveLockTest.MAX_LOCK_POWER, TurretHiveLockTest.lockPower(5000), 1e-9);
        assertEquals(-TurretHiveLockTest.MAX_LOCK_POWER, TurretHiveLockTest.lockPower(-5000), 1e-9);
        double small = TurretHiveLockTest.lockPower(100);
        assertTrue(small > 0 && small < TurretHiveLockTest.MAX_LOCK_POWER);
    }

    @Test
    public void targetsOutsideTheTravelGoToTheNearestEnd() {
        double tpd = TurretHiveLockTest.TICKS_PER_DEGREE;
        double low = 0, high = 270 * tpd;
        assertEquals(100 * tpd, TurretHiveLockTest.reachable(100 * tpd, low, high), 1e-6);
        assertEquals(270 * tpd, TurretHiveLockTest.reachable(300 * tpd, low, high), 1e-6);
        assertEquals(0, TurretHiveLockTest.reachable(-40 * tpd, low, high), 1e-6);
        // -100 deg is the same direction as +260 deg, which is inside the travel
        assertEquals(260 * tpd, TurretHiveLockTest.reachable(-100 * tpd, low, high), 1e-6);
    }

    @Test
    public void searchSweepTurnsBackAtEachEnd() {
        assertEquals(1, TurretHiveLockTest.sweepDirection(50, 0, 100, 1));
        assertEquals(-1, TurretHiveLockTest.sweepDirection(100, 0, 100, 1));
        assertEquals(-1, TurretHiveLockTest.sweepDirection(50, 0, 100, -1));
        assertEquals(1, TurretHiveLockTest.sweepDirection(0, 0, 100, -1));
    }
}
