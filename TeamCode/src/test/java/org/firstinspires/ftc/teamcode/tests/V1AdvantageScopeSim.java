package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.codeblooded.ftcodesim.input.DefaultKeybinds;
import org.codeblooded.ftcodesim.input.Keys;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.codeblooded.ftcodesim.simulator.OpModeLifecycle;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Assume;
import org.junit.Test;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Translation3d;

import java.lang.reflect.Proxy;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Version 1 (the real op mode, unchanged) on a simulated BIOBUZZ field, shown in AdvantageScope.
 * <p>V1_SIM=window opens a pretend Driver Station: pick "SIM V1 Vision Collect And Shoot", Init, Start, then
 * hold Space (gamepad A). In AdvantageScope: File, Connect to Simulator, RLOG Server.
 * <p>V1_SIM=record plays V1_SIM_SECONDS with A held (let go when the screen says so) and writes TeamCode/sim-logs/*.rlog to open later.
 * <p>Neither runs with the normal tests.
 */
public class V1AdvantageScopeSim {
    private static final int NECTAR = 8; // on the floor: in a match some falls out of each hive when it first tips, and players add more
    private static V1SimSensors sensors;
    private static V1SimWorld world;
    private static V1SimDrivetrain drivetrain;
    private static int letGoes;
    private static volatile int loops;
    private static volatile double totalLoopMs;
    private static volatile double slowestLoopMs;

    /** V1 with the simulated ball camera, and its telemetry sent to the window and to AdvantageScope. */
    @TeleOp(name = "SIM V1 Vision Collect And Shoot", group = "V1")
    public static class SimV1 extends V1VisionCollectShoot {
        @Override
        public void init() {
            telemetry = shownAndLogged(telemetry);
            super.init();
        }

        /** FTCodeSim moves nothing in a loop that takes over 10 ms, so move everything here as well. */
        @Override
        public void loop() {
            ((SimHardwareMap) hardwareMap).update();
            long from = System.nanoTime();
            super.loop();
            double milliseconds = (System.nanoTime() - from) / 1e6;
            Logger.recordOutput("Sim/V1 loop ms", milliseconds);
            loops++;
            totalLoopMs += milliseconds;
            slowestLoopMs = Math.max(slowestLoopMs, milliseconds);
        }

        @Override
        protected ElementVision openVision() {
            return sensors.camera;
        }
    }

    @Test
    public void window() throws Exception {
        Assume.assumeTrue("window".equals(System.getenv("V1_SIM")));
        SimConfig config = new SimConfig();
        config.simHardwareMap = buildRobot(seed());
        config.field = SeasonField.BIOBUZZ;
        config.autoConfigureAscope = false; // it expects AdvantageScope in one exact place
        config.gamepad1Keybinds = new DefaultKeybinds() {
            @Override
            public Gamepad keybinds(Gamepad gamepad) {
                super.keybinds(gamepad).a |= button(Keys.SPACE);
                return gamepad;
            }
        };
        new FTCodeSim(config).run();
    }

    @Test
    public void record() throws Exception {
        Assume.assumeTrue("record".equals(System.getenv("V1_SIM")));
        String asked = System.getenv("V1_SIM_SECONDS");
        double seconds = asked == null ? 120 : Double.parseDouble(asked);
        OpModeLifecycle run = new OpModeLifecycle(new SimV1(), new SimTelemetry(), buildRobot(seed()), 10);
        Throwable[] failure = new Throwable[1];
        Thread robot = new Thread(run::runOpMode, "sim robot");
        robot.setUncaughtExceptionHandler((thread, error) -> failure[0] = error);
        robot.start();
        Thread.sleep(1000);
        run.isStarted = true;
        for (int s = 0; s < seconds && robot.isAlive(); s++) {
            holdAOrLetGo(run);
            Thread.sleep(1000);
            if (s % 2 == 1) {
                System.out.printf(Locale.US, "SIM %3ds picked=%d shots=%d scored=%d tips=%d touching=%.0fs | holds %d, robot counts %s | %s | %s | %s%n", s + 1,
                        world.picked, world.shots, world.scored, world.tips, drivetrain.touchingSeconds(),
                        world.count(V1SimWorld.Where.ROBOT), SHOWN.get("balls inside"), SHOWN.get("doing"), SHOWN.get("robot (x, y, heading)"), SHOWN.get("route"));
            }
        }
        System.out.printf(Locale.US, "SIM let go of A %d times; V1 loop: %d loops, %.1f ms on average, slowest %.0f ms%n", letGoes, loops, totalLoopMs / loops, slowestLoopMs);
        int picked = world.picked;
        run.isStopped = true;
        robot.join(5000);
        if (failure[0] != null) {
            throw new AssertionError("the op mode crashed", failure[0]);
        }
        assertTrue("it picked up a ball", picked > 0);
    }

    /** Holds A, and lets go for a second when the Driver Station says to. */
    private static void holdAOrLetGo(OpModeLifecycle run) throws Exception {
        String doing = SHOWN.get("doing");
        Gamepad driver = new Gamepad();
        driver.a = doing == null || !doing.contains("let go of A");
        letGoes += driver.a ? 0 : 1;
        run.latestGamepad1Data = driver.toByteArray();
    }

    @Test
    public void redHiveIsOnTheRedSideInAdvantageScope() {
        // AdvantageScope turns these into (y, -x) with red on the left (its center-rotated FTC field)
        Translation3d middle = V1SimWorld.toAdvantageScope(70.75, 70.75, 0);
        assertEquals(0, middle.getX(), 1e-9);
        assertEquals(0, middle.getY(), 1e-9);
        assertTrue(V1SimWorld.toAdvantageScope(V1VisionCollectShoot.RED_HIVE_X, 70.75, 0).getY() < 0);
        assertTrue(V1SimWorld.toAdvantageScope(V1VisionCollectShoot.BLUE_HIVE_X, 70.75, 0).getY() > 0);
    }

    @Test
    public void robotHitsTheHiveFrameButNotTheShootingSpots() {
        assertTrue(V1SimWorld.hitsStructure(47, 70, 0));
        assertTrue(V1SimWorld.hitsStructure(40, 70, 0));
        assertFalse(V1SimWorld.hitsStructure(37, 70, 0));
        assertTrue("its corner sticks out further when turned", V1SimWorld.hitsStructure(37, 70, Math.PI / 4));
        assertFalse(V1SimWorld.hitsStructure(57.56, 30.09, Math.PI / 2));
        assertFalse(V1SimWorld.hitsStructure(57.56, 111.41, Math.PI / 2));
    }

    private static long seed() {
        String asked = System.getenv("V1_SIM_SEED");
        return asked == null ? 1 : Long.parseLong(asked);
    }

    private static SimHardwareMap buildRobot(long seed) {
        SimHardwareMap map = new SimHardwareMap();
        drivetrain = new V1SimDrivetrain(PickupSimulation.drivetrainConfig());
        map.register(drivetrain);
        map.register(RobotConfig.PINPOINT, new V1SimPinpoint(drivetrain));
        sensors = new V1SimSensors();
        sensors.register(map);
        world = new V1SimWorld(drivetrain, sensors, seed);
        world.resetWithNectar(NECTAR);
        map.register(world); // after the drivetrain, so it sees where the robot has just moved to
        return map;
    }

    private static final Map<String, String> SHOWN = new ConcurrentHashMap<>();

    /** FTCodeSim's telemetry shows lines but drops addData, which is what our op modes use. */
    private static Telemetry shownAndLogged(Telemetry window) {
        return (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(), new Class<?>[] {Telemetry.class},
                (proxy, method, args) -> {
                    if (!method.getName().equals("addData")) {
                        return method.invoke(window, args);
                    }
                    String caption = (String) args[0];
                    String value = args.length == 3 && args[2] instanceof Object[]
                            ? String.format(Locale.US, (String) args[1], (Object[]) args[2])
                            : String.valueOf(args[args.length - 1]);
                    SHOWN.put(caption, value);
                    window.addLine(caption + ": " + value);
                    Logger.recordOutput("Driver Station/" + caption, value);
                    return null;
                });
    }
}
