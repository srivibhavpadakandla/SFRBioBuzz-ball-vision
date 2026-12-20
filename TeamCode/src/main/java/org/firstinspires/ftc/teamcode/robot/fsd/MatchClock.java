package org.firstinspires.ftc.teamcode.robot.fsd;

import java.util.Locale;

/**
 * The TELEOP clock, started when the drivers press START: how long is left and which part of the
 * period it is. ENDGAME is the last 60 s (NECTAR may go into FLOWERS, the human player enters the
 * rest of the NECTAR); in the last {@link #PARK_LEFT_S} self-driving drives to the park spot.
 */
public final class MatchClock {
    public static final double TELEOP_S = 120;
    public static final double ENDGAME_LEFT_S = 60;
    public static final double PARK_LEFT_S = 10;

    public enum Phase { WAITING, TELEOP, ENDGAME, PARK, OVER }

    private double startS = Double.NaN;

    /** Call from the OpMode's start(), with the time source the loop will use. */
    public void start(double nowS) {
        startS = nowS;
    }

    public boolean started() {
        return !Double.isNaN(startS);
    }

    public double timeLeft(double nowS) {
        if (!started()) {
            return TELEOP_S;
        }
        return Math.max(0, TELEOP_S - (nowS - startS));
    }

    public Phase phase(double nowS) {
        if (!started()) {
            return Phase.WAITING;
        }
        double left = timeLeft(nowS);
        if (left <= 0) {
            return Phase.OVER;
        } else if (left <= PARK_LEFT_S) {
            return Phase.PARK;
        } else if (left <= ENDGAME_LEFT_S) {
            return Phase.ENDGAME;
        }
        return Phase.TELEOP;
    }

    /** For telemetry, e.g. "1:05 left, TELEOP". */
    public String describe(double nowS) {
        int left = (int) Math.ceil(timeLeft(nowS));
        return String.format(Locale.US, "%d:%02d left, %s", left / 60, left % 60, phase(nowS));
    }
}
