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
 * Closed loop for HiveAim: a simulated turret and a Limelight tilted up on it that sees our hive's tags
 * (and the other alliance's) with real latency. Checks it locks on for both alliances, ignores the other
 * hive, aims from the odometry when no tag is in view, and never goes past the turret limits.
 */
public class HiveAimSimulationTest {
    private static final double DT = 0.01;
    private static final double DEG_PER_SEC_AT_FULL = 360;
    private static final double STICTION_POWER = 0.05;
    private static final double LATENCY = 0.04;
    private static final double FRAME_PERIOD = 1 / 30.0;
    private static final double HALF_FOV_X = 27.25;
    private static final double HALF_FOV_Y = 21.0;
    private static final double PITCH = 62.6;
    private static final double ELEVATION = 60;

    private double now;
    private double ticks;
    private double power;
    private double maxTicksSeen;
    private double minTicksSeen;
    private Turret turret;
    private HiveAim aim;
    private boolean onTarget;

    private void build(double startDegrees, RobotConfig.AllianceColor alliance) {
        now = 0;
        ticks = startDegrees * Turret.ticksPerDegree();
        maxTicksSeen = ticks;
        minTicksSeen = ticks;
        Turret.clockSeconds = () -> now;
        CRServo s1 = mock(CRServo.class);
        doAnswer(inv -> {
            power = inv.getArgument(0);
            return null;
        }).when(s1).setPower(anyDouble());
        DcMotorEx encoder = mock(DcMotorEx.class);
        when(encoder.getCurrentPosition()).thenAnswer(inv -> (int) Math.round(-ticks));
        turret = new Turret(s1, mock(CRServo.class), encoder, mock(TouchSensor.class));
        aim = new HiveAim(turret, alliance);
    }

    @After
    public void restoreClock() {
        Turret.clockSeconds = () -> System.nanoTime() / 1e9;
    }

    private static LLResultTypes.FiducialResult tag(int id, double tx, double ty, double area) {
        LLResultTypes.FiducialResult t = mock(LLResultTypes.FiducialResult.class);
        when(t.getFiducialId()).thenReturn(id);
        when(t.getTargetXDegrees()).thenReturn(tx);
        when(t.getTargetYDegrees()).thenReturn(ty);
        when(t.getTargetArea()).thenReturn(area);
        return t;
    }

    /** {tx, ty} of a point leftOfTurretDegrees to the left, as the tilted camera sees it; null if out of the picture. */
    private static double[] seen(double leftOfTurretDegrees) {
        double d = Math.toRadians(leftOfTurretDegrees);
        double e = Math.toRadians(ELEVATION);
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

    /**
     * Runs for seconds with our hive at hiveDegrees (turret frame, left +) carrying tag ourTag, the other hive
     * otherDegrees away carrying otherTag. odometryDegrees is where the odometry says our hive is; camera false
     * means the Limelight sees nothing. Returns the final |error| to our hive in degrees.
     */
    private double run(double hiveDegrees, int ourTag, double otherDegrees, int otherTag,
                       double odometryDegrees, boolean camera, double seconds) {
        List<double[]> pending = new ArrayList<>();
        double nextFrame = 0;
        double end = now + seconds;
        while (now < end) {
            if (now >= nextFrame) {
                pending.add(new double[] {now + LATENCY, ticks / Turret.ticksPerDegree()});
                nextFrame += FRAME_PERIOD;
            }
            List<LLResultTypes.FiducialResult> tags = null;
            double age = 0;
            if (!pending.isEmpty() && pending.get(0)[0] <= now + 1e-9) {
                double[] frame = pending.remove(0);
                tags = new ArrayList<>();
                double[] ours = seen(hiveDegrees - frame[1]);
                if (camera && ours != null) {
                    tags.add(tag(ourTag, ours[0], ours[1], 0.5));
                }
                double[] other = seen(otherDegrees - frame[1]);
                if (camera && other != null) {
                    tags.add(tag(otherTag, other[0], other[1], 0.8));
                }
                age = LATENCY;
            }
            onTarget = aim.update(tags, age, odometryDegrees * Turret.ticksPerDegree(), now);
            double speed = Math.abs(power) < STICTION_POWER ? 0 : power * DEG_PER_SEC_AT_FULL;
            ticks += speed * DT * Turret.ticksPerDegree();
            maxTicksSeen = Math.max(maxTicksSeen, ticks);
            minTicksSeen = Math.min(minTicksSeen, ticks);
            now += DT;
        }
        double want = Turret.reachableTicks(hiveDegrees * Turret.ticksPerDegree(), ticks,
                Turret.travelLowTicks(), Turret.travelHighTicks()) / Turret.ticksPerDegree();
        return Math.abs(want - ticks / Turret.ticksPerDegree());
    }

    private void assertNeverPastTheLimits() {
        assertTrue("past MAX_TURRET_TICKS: " + maxTicksSeen, maxTicksSeen <= RobotConfig.MAX_TURRET_TICKS);
        assertTrue("past MIN_TURRET_TICKS: " + minTicksSeen, minTicksSeen >= RobotConfig.MIN_TURRET_TICKS);
    }

    @Test
    public void onTheWayItTurnsToWhereTheHiveWillBe() {
        build(0, RobotConfig.AllianceColor.RED);
        run(15, 33, 30, 40, 15, true, 1); // following the tag it sees

        for (int i = 0; i < 400; i++) {
            aim.turnAhead(100 * Turret.ticksPerDegree());
            ticks += (Math.abs(power) < STICTION_POWER ? 0 : power * DEG_PER_SEC_AT_FULL) * DT * Turret.ticksPerDegree();
            now += DT;
        }

        assertEquals("at where the hive will be", 100, ticks / Turret.ticksPerDegree(), Turret.llUnlockDegrees);
        assertEquals(HiveAim.Source.ODOMETRY, aim.getSource());
    }

    @Test
    public void redLocksOntoTheRedHiveAndIgnoresTheBlueOne() {
        build(0, RobotConfig.AllianceColor.RED);
        double error = run(15, 33, 30, 40, 0, true, 4);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertTrue(onTarget);
        assertEquals(HiveAim.Source.LIMELIGHT, aim.getSource());
        assertNeverPastTheLimits();
    }

    @Test
    public void blueLocksOntoTheBlueHiveAndIgnoresTheRedOne() {
        build(0, RobotConfig.AllianceColor.BLUE);
        double error = run(-15, 42, -30, 34, 0, true, 4);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertTrue(onTarget);
        assertNeverPastTheLimits();
    }

    @Test
    public void limelightCorrectsAnOdometryAimThatIsOff() {
        // The odometry thinks the hive is 12 degrees from where it really is (the robot has been pushed).
        build(0, RobotConfig.AllianceColor.RED);
        double error = run(20, 31, 200, 40, 8, true, 5);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertEquals(HiveAim.Source.LIMELIGHT, aim.getSource());
    }

    @Test
    public void aimsFromTheOdometryWithNoTagInViewAndThenFindsTheTag() {
        build(0, RobotConfig.AllianceColor.RED);
        // hive far outside the picture; the odometry brings it into view, then the Limelight takes over
        double error = run(120, 32, 300, 40, 115, true, 8);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertEquals(HiveAim.Source.LIMELIGHT, aim.getSource());
        assertNeverPastTheLimits();
    }

    @Test
    public void staysOnTheOdometryAimWhenTheCameraSeesNothing() {
        build(0, RobotConfig.AllianceColor.RED);
        double error = run(40, 32, 300, 40, 40, false, 5);
        assertTrue("error " + error, error < Turret.llUnlockDegrees);
        assertEquals(HiveAim.Source.ODOMETRY, aim.getSource());
        assertTrue(onTarget);
        assertNeverPastTheLimits();
    }
}
