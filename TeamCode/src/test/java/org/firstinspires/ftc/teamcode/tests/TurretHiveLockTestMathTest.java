package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.junit.Test;

public class TurretHiveLockTestMathTest {
    private static final double PER_DEG = Turret.ticksPerDegree();

    @Test
    public void odometryAimPointsTheTurretAtTheHive() {
        // Hive straight ahead: turret at zero. Hive to the left: positive. Robot turned left 90: hive ahead
        // of where it started is now 90 degrees to the robot's right.
        assertEquals(0, Turret.ticksToward(10, 0, 0), 1e-6);
        assertEquals(90 * PER_DEG, Turret.ticksToward(0, 10, 0), 1e-6);
        assertEquals(-90 * PER_DEG, Turret.ticksToward(10, 0, 90), 1e-6);
        assertEquals(-170 * PER_DEG, Turret.ticksToward(10, 0, 170), 1e-6);
    }

    @Test
    public void hiveToTheRightTurnsTheTurretRight() {
        Turret.llDirection = 1;
        assertEquals(1000 - 10 * PER_DEG, Turret.limelightTargetTicks(10, 1000), 1e-6);
        assertEquals(1000 + 10 * PER_DEG, Turret.limelightTargetTicks(-10, 1000), 1e-6);
        Turret.llDirection = -1;
        assertEquals(1000 + 10 * PER_DEG, Turret.limelightTargetTicks(10, 1000), 1e-6);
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
        assertEquals(100 * PER_DEG, Turret.reachableTicks(100 * PER_DEG, 0, low, high), 1e-6);
        assertEquals(270 * PER_DEG, Turret.reachableTicks(300 * PER_DEG, 0, low, high), 1e-6);
        assertEquals(0, Turret.reachableTicks(-40 * PER_DEG, 0, low, high), 1e-6);
        assertEquals(260 * PER_DEG, Turret.reachableTicks(-100 * PER_DEG, 0, low, high), 1e-6);
    }

    @Test
    public void withTwoWaysToPointItPicksTheOneNearestTheTurret() {
        double low = -270 * PER_DEG, high = 270 * PER_DEG;
        // 100 deg and -260 deg are the same direction; both are inside +-270
        assertEquals(100 * PER_DEG, Turret.reachableTicks(100 * PER_DEG, 50 * PER_DEG, low, high), 1e-6);
        assertEquals(-260 * PER_DEG, Turret.reachableTicks(100 * PER_DEG, -200 * PER_DEG, low, high), 1e-6);
    }

    @Test
    public void travelIs270EachWayButNeverPastTheMeasuredLimits() {
        double tol = RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
        assertEquals(Math.max(RobotConfig.MIN_TURRET_TICKS + tol, -270 * PER_DEG), Turret.travelLowTicks(), 1e-6);
        assertEquals(Math.min(RobotConfig.MAX_TURRET_TICKS - tol, 270 * PER_DEG), Turret.travelHighTicks(), 1e-6);
        assertTrue(Turret.travelLowTicks() >= -270 * PER_DEG - 1e-6);
        assertTrue(Turret.travelHighTicks() <= 270 * PER_DEG + 1e-6);
        assertTrue(Turret.travelLowTicks() >= RobotConfig.MIN_TURRET_TICKS);
        assertTrue(Turret.travelHighTicks() <= RobotConfig.MAX_TURRET_TICKS);
    }

    @Test
    public void reachableMeansSomeWholeTurnOfItIsInsideTheTravel() {
        assertTrue(Turret.isReachable(0));
        assertTrue(Turret.isReachable(Turret.travelHighTicks()));
        double gapMiddle = (Turret.travelHighTicks() + Turret.travelLowTicks() + RobotConfig.TURRET_TICKS_PER_REV) / 2;
        boolean travelCoversAFullTurn = Turret.travelHighTicks() - Turret.travelLowTicks() >= RobotConfig.TURRET_TICKS_PER_REV;
        assertEquals(travelCoversAFullTurn, Turret.isReachable(gapMiddle));
    }

    @Test
    public void searchSweepTurnsBackAtEachEnd() {
        assertEquals(1, Turret.sweepDirection(50, 0, 100, 1));
        assertEquals(-1, Turret.sweepDirection(100, 0, 100, 1));
        assertEquals(-1, Turret.sweepDirection(50, 0, 100, -1));
        assertEquals(1, Turret.sweepDirection(0, 0, 100, -1));
    }
}
