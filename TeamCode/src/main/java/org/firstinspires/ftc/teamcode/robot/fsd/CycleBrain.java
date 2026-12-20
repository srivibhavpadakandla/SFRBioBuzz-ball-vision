package org.firstinspires.ftc.teamcode.robot.fsd;

/**
 * The scripted cycle: collect balls, drive to the shooting spot, shoot, repeat. It needs no
 * training, so it works from day one, and it is what the network has to beat.
 *
 * <p>Pure logic: it is given the world and the shooting spot and says what to do. The teleop
 * drives it and keeps the driver in charge (any stick takes over).
 */
public class CycleBrain {
    public enum Phase { COLLECT, GO_SHOOT, SHOOT }

    public static final int FULL = 4;
    /** Go shoot what we have if collecting takes longer than this. */
    public static final double COLLECT_TIMEOUT_S = 6;
    public static final double AT_SPOT_IN = 6;
    public static final double SHOOT_MAX_S = 2.5;
    /** Keep feeding at least this long, as the ball counter can miss balls. */
    public static final double SHOOT_MIN_S = 0.8;
    /** Turn to look around when no ball is in view, radians per step. */
    public static final double SEARCH_TURN_RAD = 0.6;

    private Phase phase = Phase.COLLECT;
    private double phaseStartS = Double.NaN;

    public Phase phase() {
        return phase;
    }

    /** Starts over from collecting: call when the driver lets go of the button. */
    public void reset() {
        phase = Phase.COLLECT;
        phaseStartS = Double.NaN;
    }

    public DriveAction step(WorldState w, double shootX, double shootY, double nowS) {
        if (Double.isNaN(phaseStartS)) {
            phaseStartS = nowS;
        }
        double inPhase = nowS - phaseStartS;
        switch (phase) {
            case COLLECT:
                if (w.ballsHeld >= FULL || (w.ballsHeld > 0 && inPhase > COLLECT_TIMEOUT_S)) {
                    return enter(Phase.GO_SHOOT, nowS, w, shootX, shootY);
                }
                return collect(w);
            case GO_SHOOT:
                if (Math.hypot(shootX - w.x, shootY - w.y) <= AT_SPOT_IN) {
                    return enter(Phase.SHOOT, nowS, w, shootX, shootY);
                }
                return goShoot(shootX, shootY);
            default: // SHOOT
                boolean empty = w.ballsHeld <= 0 && inPhase >= SHOOT_MIN_S;
                if (empty || inPhase >= SHOOT_MAX_S) {
                    return enter(Phase.COLLECT, nowS, w, shootX, shootY);
                }
                return new DriveAction(w.x, w.y, Double.NaN, true, true, "shooting");
        }
    }

    private DriveAction enter(Phase next, double nowS, WorldState w, double shootX, double shootY) {
        phase = next;
        phaseStartS = nowS;
        return step(w, shootX, shootY, nowS);
    }

    private static DriveAction collect(WorldState w) {
        double[] ball = w.nearestBallOnField();
        if (ball == null) {
            return new DriveAction(w.x, w.y, w.heading + SEARCH_TURN_RAD, true, false, "looking for balls");
        }
        double face = Math.atan2(ball[1] - w.y, ball[0] - w.x);
        return new DriveAction(ball[0], ball[1], face, true, false, "to ball");
    }

    private static DriveAction goShoot(double shootX, double shootY) {
        return new DriveAction(shootX, shootY, Double.NaN, false, false, "to shooting spot");
    }
}
