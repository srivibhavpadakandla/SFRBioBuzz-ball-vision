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

    private static final String TINY = "fsd-mlp 1 1 36 2\n3 36\n0.08145498 0.1936573 0.07788477 -0.3071571 0.2133944 0.1052115 -0.1265611 0.1369709 0.08593054 0.06932769 0.006699187 0.1288615 -0.1735839 -0.03839824 -0.1136366 0.1411494 0.009362591 -0.06893272 -0.1842976 -0.06062079 0.00191913 -0.06496023 0.3050138 0.2372872 -0.6390271 -0.4452447 -0.04119418 -0.09951123 0.05035614 0.05122327 0.4991794 -0.2621058 -0.08900235 0.4814859 0.1524294 0.1562855 -0.1211525 -0.388455 0.03947182 0.02569487 -0.2892897 -0.1610381 -0.01698086 -0.2226801 -0.02316245 0.02250557 0.008387757 -0.1193341 0.1399478 0.2100501 0.07562467 -0.1928587 0.1724521 -0.1181905 0.2072201 -0.2526227 0.215542 -0.004729002 -0.2943329 -0.07398682 0.01275203 0.06429754 -0.231504 -0.2610103 0.04704253 -0.1100139 0.05550921 0.1790205 -0.3886229 0.05995985 0.2886521 -0.07012775 -0.1911108 0.1773056 0.05973792 0.2111617 -0.08136812 -0.3492679 -0.02592979 -0.1050827 0.1827456 0.0456397 -0.3843949 -0.2817026 0.2083111 0.1602222 -0.1509068 -0.0002472037 0.1050227 0.110404 0.2065323 0.06045424 -0.02235125 -0.06101107 0.248841 -0.5305314 -0.03268137 0.007778199 -0.335958 0.07844492 -0.1535084 0.2032802 -0.02960234 0.1577209 0.2872842 0.09025737 -0.2064095 -0.3569283\n0.1 -0.2 0.05\n5 3\n1.431632 -0.0908697 -0.5622109 0.1177854 -0.1562867 0.6957712 0.02770224 0.01122649 -0.5834519 0.3834007 -0.8441486 0.5436965 1.24429 -1.244901 -2.013668\n0 0 0 0 0\n";

    @Test
    public void networkMatchesTheTrainingScript() throws IOException {
        double[] x = new double[Features.SIZE];
        for (int i = 0; i < x.length; i++) {
            x[i] = 0.01 * i;
        }
        // From tools/fsd/train.py run on the same model and input.
        double[] expected = {0.2907848867257386, 0.023923896989879165, 0.005626720687282761,
                0.07787415492146733, 0.2527329822740917};
        assertArrayEquals(expected, MlpPolicy.parse(TINY).run(x), 1e-5);
    }

    @Test
    public void networkRefusesAModelForOtherFeatures() {
        try {
            MlpPolicy.parse(TINY.replace("fsd-mlp 1 1 36", "fsd-mlp 1 9 36"));
            fail("should refuse");
        } catch (IOException e) {
            assertTrue(e.getMessage().contains("retrain"));
        }
    }

    @Test
    public void networkActionIsMirroredBackForBlue() {
        double[] out = {0.5, 0.25, 0.1, 1, -1};
        DriveAction red = MlpPolicy.toAction(state(false, 70, 70, 0, 0, NONE, NONE), out);
        DriveAction blue = MlpPolicy.toAction(state(true, 70, 70, 0, 0, NONE, NONE), out);
        assertEquals(70 + 18, red.targetX, 1e-9);
        assertEquals(70 - 18, blue.targetX, 1e-9);
        assertEquals(red.targetY, blue.targetY, 1e-9);
        assertTrue(red.intake);
        assertFalse(red.shoot);
    }

    @Test
    public void loggerWritesRowsMatchingTheHeader() throws IOException {
        File dir = tmp.newFolder("logs");
        DriveLogger log = new DriveLogger(dir.getPath(), "Comp Teleop Red");
        double[] f = new double[Features.SIZE];
        log.log(0.0, DriveLogger.Mode.DRIVER, f, 0.5, 0, 0, true, false, null);
        log.log(0.01, DriveLogger.Mode.DRIVER, f, 0.5, 0, 0, true, false, null); // too soon: skipped
        log.log(0.06, DriveLogger.Mode.NETWORK, f, 0, 0, 0, false, true, new double[] {1, 2, 3, 4, 5});
        log.close();
        File[] files = dir.listFiles();
        assertEquals(1, files.length);
        assertTrue(files[0].getName().startsWith("CompTeleopRed_"));
        List<String> lines = Files.readAllLines(files[0].toPath(), StandardCharsets.UTF_8);
        assertEquals(3, lines.size());
        int columns = lines.get(0).split(",", -1).length;
        assertEquals(columns, lines.get(1).split(",", -1).length);
        assertEquals(columns, lines.get(2).split(",", -1).length);
        assertTrue(lines.get(2).startsWith("0.060,NETWORK,1,"));
    }

    @Test
    public void loggerTurnsOffInsteadOfCrashing() {
        DriveLogger log = new DriveLogger("/proc/no/such/place", "x");
        assertFalse(log.isOn());
        log.log(0, DriveLogger.Mode.DRIVER, new double[Features.SIZE], 0, 0, 0, false, false, null);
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
