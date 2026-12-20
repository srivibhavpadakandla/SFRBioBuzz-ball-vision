package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.junit.Test;

public class TurretHiveLockTestMathTest {
    private static final double PER_DEG = Turret.ticksPerDegree();

    @Test
    public void hiveTagsCountForTheChosenAllianceOrEither() {
        assertTrue(TurretHiveLockTest.isHiveTag(30, RobotConfig.AllianceColor.RED));
        assertFalse(TurretHiveLockTest.isHiveTag(38, RobotConfig.AllianceColor.RED));
        assertTrue(TurretHiveLockTest.isHiveTag(45, RobotConfig.AllianceColor.BLUE));
        assertTrue(TurretHiveLockTest.isHiveTag(33, null));
        assertTrue(TurretHiveLockTest.isHiveTag(41, null));
        assertFalse(TurretHiveLockTest.isHiveTag(20, null));
    }

    @Test
    public void hiveToTheRightTurnsTheTurretRight() {
        Turret.llDirection = 1;
        assertEquals(1000 - 10 * PER_DEG, Turret.limelightTargetTicks(10, 1000, true), 1e-6);
        assertEquals(-10 * PER_DEG, Turret.limelightTargetTicks(10, 1000, false), 1e-6);
        Turret.llDirection = -1;
        assertEquals(1000 + 10 * PER_DEG, Turret.limelightTargetTicks(10, 1000, true), 1e-6);
        Turret.llDirection = 1;
    }

    @Test
    public void powerIsSlowStopsOnTargetAndDoesNotJiggle() {
        assertEquals(0, Turret.limelightPower(1.0, false), 0);
        assertEquals(Turret.llMaxPower, Turret.limelightPower(90, false), 1e-9);
        assertEquals(-Turret.llMaxPower, Turret.limelightPower(-90, false), 1e-9);
        double small = Turret.limelightPower(5, false);
        assertTrue(small > 0 && small < Turret.llMaxPower);
        // once locked it stays put for small errors that would have started it moving
        assertTrue(Turret.limelightPower(2.0, false) != 0);
        assertEquals(0, Turret.limelightPower(2.0, true), 0);
    }

    @Test
    public void targetsOutsideTheTravelGoToTheNearestEnd() {
        double low = 0, high = 270 * PER_DEG;
        assertEquals(100 * PER_DEG, Turret.reachableTicks(100 * PER_DEG, low, high), 1e-6);
        assertEquals(270 * PER_DEG, Turret.reachableTicks(300 * PER_DEG, low, high), 1e-6);
        assertEquals(0, Turret.reachableTicks(-40 * PER_DEG, low, high), 1e-6);
        assertEquals(260 * PER_DEG, Turret.reachableTicks(-100 * PER_DEG, low, high), 1e-6);
    }

    @Test
    public void travelIs270Degrees() {
        assertEquals(270, (Turret.travelHighTicks() - Turret.travelLowTicks()) / PER_DEG, 1e-6);
    }

    @Test
    public void searchSweepTurnsBackAtEachEnd() {
        assertEquals(1, Turret.sweepDirection(50, 0, 100, 1));
        assertEquals(-1, Turret.sweepDirection(100, 0, 100, 1));
        assertEquals(-1, Turret.sweepDirection(50, 0, 100, -1));
        assertEquals(1, Turret.sweepDirection(0, 0, 100, -1));
    }
}
