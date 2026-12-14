import org.firstinspires.ftc.teamcode.robot.helperClasses.AutoBudget;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallAssist;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallLocator;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallMap;
import org.firstinspires.ftc.teamcode.robot.helperClasses.BallRoute;
import org.firstinspires.ftc.teamcode.robot.helperClasses.PoseHistory;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Records what the robot's real Java helper classes answer for a few hundred made-up inputs,
 * so port.test.js can check that the simulator's JavaScript copies answer the same.
 * Run from the repository root after changing any of those classes:
 *
 *   H=TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/helperClasses
 *   javac -d /tmp/golden $H/{AutoBudget,BallAssist,BallLocator,BallMap,BallRoute,PoseHistory}.java simulator/test/Golden.java
 *   java -cp /tmp/golden Golden > simulator/test/golden.jsonl
 */
public class Golden {
    private static final Random RANDOM = new Random(7);
    private static final double RADIUS = 1.4;

    public static void main(String[] args) {
        for (int i = 0; i < 120; i++) {
            locator();
        }
        for (int i = 0; i < 12; i++) {
            map();
        }
        for (int i = 0; i < 120; i++) {
            route();
        }
        for (int i = 0; i < 30; i++) {
            budget();
        }
        for (int i = 0; i < 4; i++) {
            history();
        }
        for (int i = 0; i < 80; i++) {
            assist();
        }
    }

    private static void locator() {
        double[] in = {u(4, 14), u(-45, 10), u(-5, 12), u(-6, 6), u(-20, 20), u(-0.5, 0.5), u(-0.4, 0.4),
                u(15, 60), u(-10, 10), u(0, 141), u(0, 141), u(-360, 360), u(-30, 60), u(-30, 30), u(0.01, 0.3)};
        BallLocator locator = new BallLocator(in[0], in[1], in[2], in[3], in[4]);
        double[] fromRobot = {in[12], in[13]};
        line("locator", list(in), list(
                list(locator.toRobot(in[5], in[6], RADIUS)),
                num(locator.floorDepth(in[5], in[6], RADIUS)),
                list(locator.toView(fromRobot, RADIUS)),
                num(BallLocator.sizeDepth(in[14], RADIUS)),
                list(BallLocator.solveAim(in[5], in[6], in[0], in[2], in[3], in[7], in[8], RADIUS)),
                list(BallLocator.toField(fromRobot, in[9], in[10], in[11])),
                list(BallLocator.fromField(in[12], in[13], in[9], in[10], in[11]))));
    }

    private static void map() {
        BallMap map = new BallMap(5, 3, 4, 12);
        double[][] real = new double[6][];
        for (int i = 0; i < real.length; i++) {
            real[i] = new double[] {u(5, 65), u(5, 135)};
        }
        List<String> ops = new ArrayList<>();
        List<String> out = new ArrayList<>();
        double time = 0;
        for (int step = 0; step < 24; step++) {
            double dice = RANDOM.nextDouble();
            List<BallMap.Ball> known = map.balls();
            if (dice < 0.08) {
                double[] spot = real[RANDOM.nextInt(real.length)];
                map.collected(spot[0], spot[1], 10);
                ops.add(list("\"collected\"", num(spot[0]), num(spot[1])));
            } else if (dice < 0.13 && !known.isEmpty()) {
                map.skip(known.get(0));
                ops.add(list("\"skip\""));
            } else {
                time += u(0.05, 2.5);
                final double coveredBelow = RANDOM.nextBoolean() ? 40 : 200;
                List<double[]> seen = new ArrayList<>();
                List<String> seenText = new ArrayList<>();
                for (double[] ball : real) {
                    if (RANDOM.nextDouble() < 0.1) {
                        ball[0] += u(-3, 3);
                        ball[1] += u(-3, 3);
                    }
                    if (RANDOM.nextDouble() < 0.7) {
                        double[] spot = {ball[0] + u(-0.8, 0.8), ball[1] + u(-0.8, 0.8)};
                        seen.add(spot);
                        seenText.add(list(spot));
                    }
                }
                map.update(seen, time, (x, y) -> x < coveredBelow);
                ops.add(list("\"update\"", num(time), num(coveredBelow), list(seenText.toArray(new String[0]))));
            }
            out.add(balls(map.balls()));
        }
        line("map", list(ops.toArray(new String[0])), list(out.toArray(new String[0])));
    }

    private static void route() {
        List<BallMap.Ball> balls = new ArrayList<>();
        List<String> ballText = new ArrayList<>();
        int count = RANDOM.nextInt(10);
        final double[] factor = new double[count + 1];
        for (int id = 1; id <= count; id++) {
            BallMap.Ball ball = new BallMap.Ball(id, u(0, 70), u(0, 140));
            balls.add(ball);
            double dice = RANDOM.nextDouble();
            factor[id] = dice < 0.15 ? -1 : dice < 0.5 ? u(1, 2.5) : 1; // -1 means it can't be reached
            ballText.add(list(num(id), num(ball.x), num(ball.y), num(factor[id])));
        }
        final double[] start = {u(0, 70), u(0, 140)};
        final double[] home = {u(0, 70), u(0, 140)};
        int carried = RANDOM.nextInt(4);
        double secondsLeft = u(1, 25);
        final BallRoute.Legs straight = BallRoute.straight(start, home);
        BallRoute.Legs legs = new BallRoute.Legs() {
            @Override
            public double fromStart(BallMap.Ball ball) {
                return factor[ball.id] < 0 ? Double.POSITIVE_INFINITY : factor[ball.id] * straight.fromStart(ball);
            }

            @Override
            public double toHome(BallMap.Ball ball) {
                return factor[ball.id] < 0 ? Double.POSITIVE_INFINITY : factor[ball.id] * straight.toHome(ball);
            }
        };
        List<BallMap.Ball> best = new BallRoute(30, 0.7, 4).best(balls, start, legs, carried, 4, secondsLeft);
        List<String> ids = new ArrayList<>();
        for (BallMap.Ball ball : best) {
            ids.add(num(ball.id));
        }
        line("route", list(list(ballText.toArray(new String[0])), list(start), list(home), num(carried),
                num(secondsLeft)), list(ids.toArray(new String[0])));
    }

    private static void budget() {
        double[] in = {u(0, 32), u(0, 120), u(0, 120)};
        AutoBudget budget = new AutoBudget(30, 4, 2, 30);
        line("budget", list(in), list(num(budget.untilShooting(in[0], in[2])),
                String.valueOf(budget.mustGoBack(in[0], in[1], in[2]))));
    }

    private static void history() {
        PoseHistory history = new PoseHistory(2.0);
        List<String> adds = new ArrayList<>();
        long time = 1_000_000_000L + RANDOM.nextInt(1000);
        double heading = u(-180, 180);
        for (int i = 0; i < 130; i++) {
            time += 15_000_000L + RANDOM.nextInt(10_000_000);
            heading = Math.IEEEremainder(heading + u(-8, 12), 360);
            double[] pose = {u(0, 141), u(0, 141), heading};
            history.add(time, pose[0], pose[1], pose[2]);
            adds.add(list(String.valueOf(time), list(pose)));
        }
        List<String> asks = new ArrayList<>();
        List<String> out = new ArrayList<>();
        for (int i = 0; i < 12; i++) {
            long when = time - (long) u(-0.2e9, 2.4e9);
            asks.add(String.valueOf(when));
            out.add(list(history.at(when)));
        }
        line("history", list(list(adds.toArray(new String[0])), list(asks.toArray(new String[0]))),
                list(out.toArray(new String[0])));
    }

    private static void assist() {
        List<BallMap.Ball> balls = new ArrayList<>();
        List<String> ballText = new ArrayList<>();
        int count = RANDOM.nextInt(6);
        for (int id = 1; id <= count; id++) {
            BallMap.Ball ball = new BallMap.Ball(id, u(0, 141), u(0, 141));
            balls.add(ball);
            ballText.add(list(num(id), num(ball.x), num(ball.y)));
        }
        double[] in = {u(0, 141), u(0, 141), u(-400, 400), RANDOM.nextInt(7) - 1, u(20, 180), u(-90, 90)};
        BallMap.Ball chosen = BallAssist.choose(balls, in[0], in[1], in[2], (int) in[3], in[4]);
        BallMap.Ball first = new BallMap.Ball(0, u(0, 141), u(0, 141));
        line("assist", list(list(ballText.toArray(new String[0])), list(in), list(num(first.x), num(first.y))),
                list(chosen == null ? "null" : num(chosen.id),
                        num(BallAssist.bearing(first, in[0], in[1], in[2])),
                        list(BallAssist.intakeSpot(first, in[0], in[1], 7.6)),
                        list(BallAssist.otherIntakeSpot(first, in[0], in[1], 7.6, spot -> spot[0] < first.x - 3)),
                        list(BallAssist.otherIntakeSpot(first, in[0], in[1], 7.6, spot -> false)),
                        num(BallAssist.turnPower(in[5], 0.015, 0.4))));
    }

    private static double u(double low, double high) {
        return low + (high - low) * RANDOM.nextDouble();
    }

    private static String num(double value) {
        return Double.isNaN(value) || Double.isInfinite(value) ? "null" : Double.toString(value);
    }

    private static String list(double[] values) {
        if (values == null) {
            return "null";
        }
        String[] parts = new String[values.length];
        for (int i = 0; i < values.length; i++) {
            parts[i] = num(values[i]);
        }
        return list(parts);
    }

    private static String list(String... parts) {
        return "[" + String.join(",", parts) + "]";
    }

    private static String balls(List<BallMap.Ball> balls) {
        String[] parts = new String[balls.size()];
        for (int i = 0; i < parts.length; i++) {
            parts[i] = list(num(balls.get(i).id), num(balls.get(i).x), num(balls.get(i).y));
        }
        return list(parts);
    }

    private static void line(String kind, String in, String out) {
        System.out.println("{\"kind\":\"" + kind + "\",\"in\":" + in + ",\"out\":" + out + "}");
    }
}
