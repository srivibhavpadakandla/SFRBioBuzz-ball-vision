package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.junit.After;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Closed loop: a simulated turret (servo power to speed, encoder) and a simulated Limelight 3A tilted
 * 62.6 deg up on it, seeing the red HIVE's tags (and a blue one) with real latency. The real Turret and
 * RedHiveTags code drives it the way TurretLimelightHiveLock does, and the turret must lock on without
 * ever going past the repo's turret limits.
 */
public class LimelightHiveLockSimulationTest {
    private static final double DT = 0.01;              // 100 Hz loop
    private static final double DEG_PER_SEC_AT_FULL = 360; // turret speed at power 1
    private static final double STICTION_POWER = 0.05;  // below this the turret does not move
    private static final double LATENCY = 0.04;         // picture to code, seconds
    private static final double FRAME_PERIOD = 1 / 30.0;
    private static final double HALF_FOV_X = 27.25;     // Limelight 3A, 54.5 x 42 deg
    private static final double HALF_FOV_Y = 21.0;
    private static final double PITCH = 62.6;

    private double now;
    private double ticks;
    private double power;
    private double maxTicksSeen;
    private double minTicksSeen;
    private Turret turret;
    private LimelightHiveLock lock;
    private LimelightHiveLock.Status lastStatus;

    private void build(double startDegrees) {
        now = 0;
        ticks = startDegrees * Turret.ticksPerDegree();
        maxTicksSeen = ticks;
        minTicksSeen = ticks;
        Turret.clockSeconds = () -> now;
        CRServo s1 = mock(CRServo.class);
        CRServo s2 = mock(CRServo.class);
        doAnswer(inv -> {
            power = inv.getArgument(0);
            return null;
        }).when(s1).setPower(anyDouble());
        DcMotorEx encoder = mock(DcMotorEx.class);
        when(encoder.getCurrentPosition()).thenAnswer(inv -> (int) Math.round(-ticks)); // Turret negates it
        turret = new Turret(s1, s2, encoder, mock(TouchSensor.class));
        lock = new LimelightHiveLock(turret);
    }

    @After
    public void restoreClock() {
        Turret.clockSeconds = () -> System.nanoTime() / 1e9;
    }

    private void stepPhysics() {
        double speed = Math.abs(power) < STICTION_POWER ? 0 : power * DEG_PER_SEC_AT_FULL;
        ticks += speed * DT * Turret.ticksPerDegree();
        maxTicksSeen = Math.max(maxTicksSeen, ticks);
        minTicksSeen = Math.min(minTicksSeen, ticks);
        now += DT;
    }

    private static LLResultTypes.FiducialResult tag(int id, double tx, double ty) {
        LLResultTypes.FiducialResult t = mock(LLResultTypes.FiducialResult.class);
        when(t.getFiducialId()).thenReturn(id);
        when(t.getTargetXDegrees()).thenReturn(tx);
        when(t.getTargetYDegrees()).thenReturn(ty);
        when(t.getTargetArea()).thenReturn(0.5);
        return t;
    }

    /** One tag as the tilted camera sees it, or null if it is outside the picture. */
    private static double[] seen(double leftOfTurretDegrees, double elevationDegrees) {
        double d = Math.toRadians(leftOfTurretDegrees);
        double e = Math.toRadians(elevationDegrees);
        double p = Math.toRadians(PITCH);
        double ahead = Math.cos(e) * Math.cos(d);
        double right = -Math.cos(e) * Math.sin(d);
        double up = Math.sin(e);
        double camForward = ahead * Math.cos(p) + up * Math.sin(p);
        double camUp = -ahead * Math.sin(p) + up * Math.cos(p);
        if (camForward <= 0) {
            return null;
        }
        double tx = Math.toDegrees(Math.atan(right / camForward));
        double ty = Math.toDegrees(Math.atan(camUp / camForward));
        return Math.abs(tx) <= HALF_FOV_X && Math.abs(ty) <= HALF_FOV_Y ? new double[] {tx, ty} : null;
    }

    /** Hive direction in turret degrees (left +) over time, and where a blue tag sits relative to it. */
    private interface Hive {
        double degrees(double t);
    }

    /**
     * Runs the lock for seconds; returns the last |error| in degrees between the turret and the reachable
     * hive direction. Frames are taken every FRAME_PERIOD and delivered LATENCY later.
     */
    private double run(Hive hive, double elevation, double seconds) {
        List<double[]> pending = new ArrayList<>(); // {deliverAt, turretDegAtCapture?, hiveDegAtCapture}
        double nextFrame = 0;
        double error = Double.NaN;
        while (now < seconds) {
            double turretDeg = ticks / Turret.ticksPerDegree();
            if (now >= nextFrame) {
                pending.add(new double[] {now + LATENCY, turretDeg, hive.degrees(now)});
                nextFrame += FRAME_PERIOD;
            }
            List<LLResultTypes.FiducialResult> tags = null;
            double age = 0;
            if (!pending.isEmpty() && pending.get(0)[0] <= now + 1e-9) {
                double[] frame = pending.remove(0);
                tags = new ArrayList<>();
                double rel = frame[2] - frame[1];
                double[] red = seen(rel, elevation);
                if (red != null) {
                    tags.add(tag(33, red[0], red[1]));
                }
                double[] blue = seen(rel + 15, elevation); // blue hive tag nearby: must be ignored
                if (blue != null) {
                    tags.add(tag(40, blue[0], blue[1]));
                }
                age = now - (frame[0] - LATENCY);
            }
            lastStatus = lock.update(tags, age, now);
            stepPhysics();
            double want = Turret.reachableTicks(hive.degrees(now) * Turret.ticksPerDegree(), ticks,
                    Turret.travelLowTicks(), Turret.travelHighTicks()) / Turret.ticksPerDegree();
            error = Math.abs(want - ticks / Turret.ticksPerDegree());
        }
        return error;
    }

    private void assertNeverPastTheLimits() {
        assertTrue("went past MAX_TURRET_TICKS: " + maxTicksSeen, maxTicksSeen <= RobotConfig.MAX_TURRET_TICKS);
        assertTrue("went past MIN_TURRET_TICKS: " + minTicksSeen, minTicksSeen >= RobotConfig.MIN_TURRET_TICKS);
    }

    @Test
    public void locksOntoAHiveInView() {
        build(0);
        double error = run(t -> 20, 60, 3);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertNeverPastTheLimits();
    }

    @Test
    public void locksFromBothSidesAndAtDifferentHeights() {
        for (double start : new double[] {-40, 0, 150, 280}) {
            for (double offset : new double[] {-22, -8, 8, 22}) {
                for (double elevation : new double[] {48, 62, 78}) {
                    if (seen(offset, elevation) == null) {
                        continue;
                    }
                    build(start);
                    double hive = start + offset;
                    // past the cable limit it has to go the long way round (up to ~340 deg at slow speed)
                    boolean longWay = hive > Turret.travelHighTicks() / Turret.ticksPerDegree();
                    double error = run(t -> hive, elevation, longWay ? 12 : 4);
                    assertTrue("start " + start + " offset " + offset + " elev " + elevation + ": error " + error,
                            error < Turret.llUnlockDegrees);
                    assertNeverPastTheLimits();
                }
            }
        }
    }

    @Test
    public void findsAHiveOutOfViewBySearching() {
        build(0);
        double error = run(t -> 200, 60, 15);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertNeverPastTheLimits();
    }

    @Test
    public void followsARobotTurningSlowly() {
        build(0);
        // robot spinning 20 deg/s: the hive moves 20 deg/s across the turret, from 10 to 90 deg
        double error = run(t -> 10 + 20 * Math.min(t, 4), 62, 6);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertNeverPastTheLimits();
    }

    @Test
    public void goesTheLongWayRoundInsteadOfPastTheCableLimit() {
        // the hive drifts from 250 deg past the high end (about 297 deg) to 330 deg. 330 is only
        // reachable as -30, so the turret must turn back the long way, never through the limit.
        build(250);
        double error = run(t -> Math.min(250 + 30 * t, 330), 62, 25);
        assertNeverPastTheLimits();
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertEquals(-30, ticks / Turret.ticksPerDegree(), Turret.llUnlockDegrees);
    }

    @Test
    public void stopsOnTargetInsteadOfJiggling() {
        build(0);
        run(t -> 15, 62, 3);
        double settled = ticks;
        run(t -> 15, 62, 6);
        assertEquals(settled, ticks, 1e-9); // three more seconds and it has not moved at all
        assertEquals(0, power, 0);
    }
}
