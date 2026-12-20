package org.firstinspires.ftc.teamcode.robot.fsd;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class FsdTest {
    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    private static final List<double[]> NONE = Collections.emptyList();

    private static WorldState state(boolean blue, double x, double y, double h, int balls,
                                    List<double[]> seen, List<double[]> robots) {
        return new WorldState(blue, 90, x, y, h, 10, -5, 0.3, balls, 1, seen, robots);
    }

    @Test
    public void blueIsTheMirrorOfRed() {
        List<double[]> redBalls = Collections.singletonList(new double[] {20, 6, 0});
        List<double[]> blueBalls = Collections.singletonList(new double[] {20, -6, 0});
        WorldState red = new WorldState(false, 90, 30, 50, 0.4, 10, -5, 0.3, 2, 1, redBalls,
                Collections.singletonList(new double[] {60, 70, 3, 4}));
        WorldState blue = new WorldState(true, 90, Features.FIELD_IN - 30, 50, Math.PI - 0.4, -10, -5, -0.3, 2, 1,
                blueBalls, Collections.singletonList(new double[] {Features.FIELD_IN - 60, 70, -3, 4}));
        assertArrayEquals(Features.encode(red), Features.encode(blue), 1e-9);
        assertEquals(Features.SIZE, Features.encode(red).length);
    }

    @Test
    public void featuresMatchTheSimulator() {
        WorldState w = new WorldState(false, 90, 30, 50, 0.4, 10, -5, 0.3, 2, 1,
                Collections.singletonList(new double[] {20, 6, 0}),
                Collections.singletonList(new double[] {60, 70, 3, 4}), true);
        // From tools/fsd/sim.py observe() on the same state with sensor noise off.
        double[] sim = {0.2120141343, 0.3533568905, 0.3894183423, 0.921060994, 0.1666666667, -0.08333333333,
                0.05, 0.5, 1, 0.75, 0.2777777778, 0.08333333333, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                0.4166666667, 0.2777777778, 0.05, 0.06666666667, 1, 0, 0, 0, 0, 0, 1};
        assertArrayEquals(sim, Features.encode(w), 1e-6);
    }

    @Test
    public void ballsBeyondTrainingRangeAreLeftOut() {
        // The simulator never shows the network a ball 72 in or more away; the webcam reports to 96 in.
        List<double[]> seen = Arrays.asList(new double[] {85, 0, 0}, new double[] {30, 5, 0});
        double[] f = Features.encode(state(false, 70, 70, 0, 0, seen, NONE));
        assertEquals(30 / 72.0, f[10], 1e-9);
        assertEquals(1, f[13], 1e-9);
        assertEquals(0, f[17], 1e-9); // second ball slot empty
    }

    @Test
    public void onlyPollenIsOfferedToTheNetwork() {
        List<double[]> seen = Arrays.asList(new double[] {20, 0, 1}, new double[] {40, 3, 0});
        List<double[]> kept = FsdDriver.intakeable(seen);
        assertEquals(1, kept.size());
        assertEquals(40, kept.get(0)[0], 1e-9);
    }

    @Test
    public void nearestBallsComeFirst() {
        List<double[]> seen = Arrays.asList(new double[] {40, 0, 0}, new double[] {10, 0, 1});
        double[] f = Features.encode(state(false, 70, 70, 0, 0, seen, NONE));
        assertEquals(10 / 72.0, f[10], 1e-9);
        assertEquals(1, f[12], 1e-9);
    }

    @Test
    public void cycleCollectsThenShootsThenCollects() {
        CycleBrain c = new CycleBrain();
        List<double[]> seen = Collections.singletonList(new double[] {20, 0, 0});
        DriveAction a = c.step(state(false, 70, 70, 0, 1, seen, NONE), 50, 30, 0);
        assertEquals(CycleBrain.Phase.COLLECT, c.phase());
        assertTrue(a.intake);
        assertEquals(90, a.targetX, 1e-9);
        c.step(state(false, 70, 70, 0, 4, seen, NONE), 50, 30, 1);
        assertEquals(CycleBrain.Phase.GO_SHOOT, c.phase());
        a = c.step(state(false, 52, 31, 0, 4, NONE, NONE), 50, 30, 3);
        assertEquals(CycleBrain.Phase.SHOOT, c.phase());
        assertTrue(a.shoot);
        c.step(state(false, 52, 31, 0, 0, NONE, NONE), 50, 30, 3.3);
        assertEquals("keeps feeding: the counter can miss balls", CycleBrain.Phase.SHOOT, c.phase());
        c.step(state(false, 52, 31, 0, 0, NONE, NONE), 50, 30, 4);
        assertEquals(CycleBrain.Phase.COLLECT, c.phase());
    }

    @Test
    public void cycleShootsAPartLoadAfterTheTimeout() {
        CycleBrain c = new CycleBrain();
        c.step(state(false, 70, 70, 0, 2, NONE, NONE), 50, 30, 0);
        c.step(state(false, 70, 70, 0, 2, NONE, NONE), 50, 30, CycleBrain.COLLECT_TIMEOUT_S + 0.1);
        assertEquals(CycleBrain.Phase.GO_SHOOT, c.phase());
    }

    @Test
    public void cycleTurnsToLookWhenNoBallIsSeen() {
        DriveAction a = new CycleBrain().step(state(false, 70, 70, 1, 0, NONE, NONE), 50, 30, 0);
        assertEquals(1 + CycleBrain.SEARCH_TURN_RAD, a.heading, 1e-9);
    }

    @Test
    public void safetyKeepsTargetsOnTheField() {
        double[] t = SafetyFilter.clampTarget(-20, 200, NONE);
        assertEquals(SafetyFilter.WALL_MARGIN_IN, t[0], 1e-9);
        assertEquals(Features.FIELD_IN - SafetyFilter.WALL_MARGIN_IN, t[1], 1e-9);
        t = SafetyFilter.clampTarget(52, 60, Collections.singletonList(new double[] {50, 40, 90, 100}));
        assertEquals(50, t[0], 1e-9);
    }

    @Test
    public void safetyStopsMovesAtCloseRobotsButAllowsBackingAway() {
        List<double[]> robot = Collections.singletonList(new double[] {90, 70, 0, 0});
        double[] toward = SafetyFilter.filterVelocity(10, 5, 70, 70, robot);
        assertEquals(0, toward[0], 1e-9);
        assertEquals(5, toward[1], 1e-9);
        double[] away = SafetyFilter.filterVelocity(-10, 0, 70, 70, robot);
        assertEquals(-10, away[0], 1e-9);
    }

    private static final String TINY = "fsd-mlp 1 2 37 2\n3 37\n0.08034669 0.1910223 0.07682506 -0.3029779 0.210491 0.10378 -0.1248391 0.1351072 0.08476136 0.06838442 0.006608037 0.1271082 -0.1712221 -0.03787579 -0.1120905 0.1392289 0.009235202 -0.06799481 -0.18179 -0.05979598 0.001893019 -0.06407637 0.3008637 0.2340586 -0.6303325 -0.4391867 -0.04063369 -0.09815728 0.04967099 0.05052632 0.4923875 -0.2585396 -0.08779138 0.4749348 0.1503554 0.1541591 -0.1195041 -0.3831697 0.03893476 0.02534526 -0.2853536 -0.158847 -0.01674982 -0.2196503 -0.0228473 0.02219935 0.008273632 -0.1177104 0.1380436 0.2071921 0.07459572 -0.1902347 0.1701057 -0.1165824 0.2044007 -0.2491855 0.2126093 -0.004664658 -0.2903282 -0.07298014 0.01257852 0.0634227 -0.2283541 -0.257459 0.04640246 -0.1085171 0.05475394 0.1765847 -0.3833353 0.05914404 0.2847246 -0.06917359 -0.1885106 0.1748931 0.05892512 0.2082886 -0.08026102 -0.3445158 -0.02557698 -0.1036529 0.1802591 0.04501872 -0.3791647 -0.2778698 0.2054768 0.1580422 -0.1488536 -0.0002438402 0.1035937 0.1089018 0.2037222 0.0596317 -0.02204714 -0.06018095 0.2454552 -0.523313 -0.03223671 0.007672368 -0.3313869 0.07737759 -0.1514198 0.2005143 -0.02919957 0.155575 0.2833754 0.08902932 -0.203601 -0.3520719 0.4076535 -0.02587491 -0.1600881\n0.1 -0.2 0.05\n6 3\n0.1177854 -0.1562867 0.6957712 0.02770224 0.01122649 -0.5834519 0.3834007 -0.8441486 0.5436965 1.24429 -1.244901 -2.013668 0.5036794 2.08035 -0.8172517 -1.021189 0.4808911 -0.6864463\n0 0 0 0 0 0\n";

    @Test
    public void networkMatchesTheTrainingScript() throws IOException {
        double[] x = new double[Features.SIZE];
        for (int i = 0; i < x.length; i++) {
            x[i] = 0.01 * i;
        }
        // From tools/fsd/train.py run on the same model and input.
        double[] expected = {0.018691345729292014, 0.0043960639745545425, 0.06084179152039331,
                0.19745610637257377, 0.07992878714412285, -0.16205225784171073};
        assertArrayEquals(expected, MlpPolicy.parse(TINY).run(x), 1e-5);
    }

    @Test
    public void networkRefusesAModelForOtherFeatures() {
        try {
            MlpPolicy.parse(TINY.replace("fsd-mlp 1 2 37", "fsd-mlp 1 9 37"));
            fail("should refuse");
        } catch (IOException e) {
            assertTrue(e.getMessage().contains("retrain"));
        }
    }

    @Test
    public void networkActionIsMirroredBackForBlue() {
        double[] out = {0.5, 0.25, 0.1, 1, -1, 2};
        DriveAction red = MlpPolicy.toAction(state(false, 70, 70, 0, 0, NONE, NONE), out);
        DriveAction blue = MlpPolicy.toAction(state(true, 70, 70, 0, 0, NONE, NONE), out);
        assertEquals(70 + 18, red.targetX, 1e-9);
        assertEquals(70 - 18, blue.targetX, 1e-9);
        assertEquals(red.targetY, blue.targetY, 1e-9);
        assertTrue(red.intake);
        assertFalse(red.shoot);
        assertTrue(red.ramp);
    }

    @Test
    public void loggerWritesRowsMatchingTheHeader() throws IOException {
        File dir = tmp.newFolder("logs");
        DriveLogger log = new DriveLogger(dir.getPath(), "Comp Teleop Red");
        double[] f = new double[Features.SIZE];
        log.log(0.0, DriveLogger.Mode.DRIVER, f, 0.5, 0, 0, true, false, false, null);
        log.log(0.01, DriveLogger.Mode.DRIVER, f, 0.5, 0, 0, true, false, false, null); // too soon: skipped
        log.log(0.06, DriveLogger.Mode.NETWORK, f, 0, 0, 0, false, true, true, new double[] {1, 2, 3, 4, 5, 6});
        log.close();
        File[] files = dir.listFiles();
        assertEquals(1, files.length);
        assertTrue(files[0].getName().startsWith("CompTeleopRed_"));
        List<String> lines = Files.readAllLines(files[0].toPath(), StandardCharsets.UTF_8);
        assertEquals(3, lines.size());
        int columns = lines.get(0).split(",", -1).length;
        assertEquals(columns, lines.get(1).split(",", -1).length);
        assertEquals(columns, lines.get(2).split(",", -1).length);
        assertTrue(lines.get(2).startsWith("0.060,NETWORK,2,"));
    }

    @Test
    public void loggerTurnsOffInsteadOfCrashing() {
        DriveLogger log = new DriveLogger("/proc/no/such/place", "x");
        assertFalse(log.isOn());
        log.log(0, DriveLogger.Mode.DRIVER, new double[Features.SIZE], 0, 0, 0, false, false, false, null);
        assertTrue(log.status().startsWith("OFF"));
    }

    @Test
    public void shadowCountsAgreement() {
        ShadowStats s = new ShadowStats();
        WorldState w = state(false, 70, 70, 0, 0, NONE, NONE);
        s.add(w, new DriveAction(80, 70, Double.NaN, true, false, "n"), 20, 0, true, false);
        s.add(w, new DriveAction(70, 80, Double.NaN, false, false, "n"), 20, 0, true, false);
        assertEquals(0.5, s.intakeAgreement(), 1e-9);
        assertEquals(1.0, s.shootAgreement(), 1e-9);
        assertEquals(45, s.meanDirectionErrorDeg(), 1e-9);
    }

    @Test
    public void hiveSidesMapToSigns() {
        assertEquals(1, FsdDriver.hiveUpOf(org.firstinspires.ftc.teamcode.robot.RobotConfig.TipState.PARK_IDK));
        assertEquals(-1, FsdDriver.hiveUpOf(org.firstinspires.ftc.teamcode.robot.RobotConfig.TipState.GARDEN));
        assertEquals(0, FsdDriver.hiveUpOf(org.firstinspires.ftc.teamcode.robot.RobotConfig.TipState.IDK));
    }
}
