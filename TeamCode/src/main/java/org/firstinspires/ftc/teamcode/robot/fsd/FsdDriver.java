package org.firstinspires.ftc.teamcode.robot.fsd;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.avoidance.RobotAvoidance;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Joins the self-driving parts to the robot: builds the {@link WorldState} each loop, runs the
 * scripted cycle or the network, drives the chosen target behind the {@link SafetyFilter}, runs
 * the network in shadow mode while the driver drives, and logs everything for training.
 */
public class FsdDriver {
    /** Re-send the hold target only when it moves this much, inches, or turns this much, radians. */
    /** Our intake takes POLLEN only; NECTAR is never offered to the network (sim.py OUR_NECTAR_INTAKE). */
    public static final boolean CAN_INTAKE_NECTAR = false;
    private static final double RETARGET_IN = 2;
    private static final double RETARGET_RAD = Math.toRadians(5);

    private final Drivetrain drivetrain;
    private final RobotAvoidance avoidance;
    private final List<double[]> structures;
    private final RobotConfig.AllianceColor alliance;
    private final PoseFactory poses = PoseFactory.degrees();
    private final CycleBrain cycle = new CycleBrain();
    private final ShadowStats shadow = new ShadowStats();
    private final DriveLogger logger;
    private final MlpPolicy policy;
    private final String policyProblem;
    private double[] lastTarget;
    private DriveAction lastAction;

    public FsdDriver(Drivetrain drivetrain, RobotAvoidance avoidance, List<double[]> structures,
                     RobotConfig.AllianceColor alliance, String opModeName) {
        this.drivetrain = drivetrain;
        this.avoidance = avoidance;
        this.structures = structures;
        this.alliance = alliance;
        this.logger = new DriveLogger(DriveLogger.DEFAULT_DIR, opModeName);
        MlpPolicy loaded = null;
        String problem = "";
        try {
            loaded = MlpPolicy.load(MlpPolicy.DEFAULT_PATH);
        } catch (IOException | RuntimeException e) {
            problem = e.getMessage();
        }
        policy = loaded;
        policyProblem = problem;
    }

    public static int hiveUpOf(RobotConfig.TipState state) {
        if (state == RobotConfig.TipState.PARK || state == RobotConfig.TipState.PARK_IDK) {
            return 1;
        }
        if (state == RobotConfig.TipState.GARDEN || state == RobotConfig.TipState.GARDEN_IDK) {
            return -1;
        }
        return 0;
    }

    public WorldState observe(double timeLeftS, int ballsHeld, RobotConfig.TipState hive, boolean rampDown) {
        Pose p = drivetrain.follower.pose();
        double[] v = drivetrain.getRobotTranslationalVelocity();
        boolean blue = alliance == RobotConfig.AllianceColor.BLUE;
        return new WorldState(blue, timeLeftS, p.x(), p.y(), p.heading(),
                v[0], v[1], drivetrain.getRobotAngularVelocity(), ballsHeld, hiveUpOf(hive),
                intakeable(avoidance.ballsFor(blue)), avoidance.robots(), rampDown);
    }

    /** The balls our robot can pick up, from {forward, left, isNectar} sightings. */
    public static List<double[]> intakeable(List<double[]> balls) {
        List<double[]> out = new ArrayList<>();
        for (double[] b : balls) {
            if (CAN_INTAKE_NECTAR || b[2] == 0) {
                out.add(b);
            }
        }
        return out;
    }

    public boolean hasNetwork() {
        return policy != null;
    }

    /** The scripted cycle's next step. In {@link CycleBrain.Phase#GO_SHOOT} the caller plans the path. */
    public DriveAction scripted(WorldState w, double nowS) {
        Pose spot = drivetrain.bestShootTarget(drivetrain.follower.pose(), alliance);
        lastAction = cycle.step(w, spot.x(), spot.y(), nowS);
        return lastAction;
    }

    public CycleBrain.Phase cyclePhase() {
        return cycle.phase();
    }

    /** The network's next step, or null when no model is loaded. */
    public DriveAction network(WorldState w) {
        if (policy == null) {
            return null;
        }
        lastAction = MlpPolicy.toAction(w, policy.run(Features.encode(w)));
        return lastAction;
    }

    /** Drives toward the action's target, kept on the field and away from robots. */
    public void execute(DriveAction a, WorldState w) {
        double[] t = SafetyFilter.clampTarget(a.targetX, a.targetY, structures);
        double[] step = SafetyFilter.filterVelocity(t[0] - w.x, t[1] - w.y, w.x, w.y, avoidance.robots());
        double heading = Double.isNaN(a.heading) ? w.heading : a.heading;
        double[] target = {w.x + step[0], w.y + step[1], heading};
        boolean moved = lastTarget == null
                || Math.hypot(target[0] - lastTarget[0], target[1] - lastTarget[1]) > RETARGET_IN
                || Math.abs(Math.atan2(Math.sin(target[2] - lastTarget[2]), Math.cos(target[2] - lastTarget[2]))) > RETARGET_RAD;
        if (moved) {
            drivetrain.follower.hold(poses.of(target[0], target[1], Math.toDegrees(target[2])));
            lastTarget = target;
        }
    }

    /** The driver took back control or let go: start the cycle over next time. */
    public void release() {
        cycle.reset();
        lastTarget = null;
        lastAction = null;
    }

    /**
     * Logs this loop and, while the driver drives, scores the network against them.
     *
     * @param axial driver's sticks as read (0 when not driving)
     */
    public void record(double nowS, DriveLogger.Mode mode, WorldState w, double axial, double lateral, double yaw,
                       boolean intake, boolean shoot, boolean ramp) {
        double[] features = Features.encode(w);
        double[] net = null;
        if (policy != null) {
            net = policy.run(features);
            if (mode == DriveLogger.Mode.DRIVER) {
                shadow.add(w, MlpPolicy.toAction(w, net), w.vx, w.vy, intake, shoot);
            }
        }
        logger.log(nowS, mode, features, axial, lateral, yaw, intake, shoot, ramp, net);
    }

    public String status() {
        String net = policy != null ? "loaded; shadow " + shadow.summary() : "none (" + policyProblem + ")";
        String doing = lastAction == null ? "-" : lastAction.why;
        return String.format(Locale.US, "log %s | network %s | doing: %s", logger.status(), net, doing);
    }

    public void close() {
        logger.close();
    }
}
