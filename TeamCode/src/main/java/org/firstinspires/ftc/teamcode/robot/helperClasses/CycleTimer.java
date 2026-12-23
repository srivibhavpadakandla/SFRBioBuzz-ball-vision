package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.Arrays;
import java.util.Locale;

/** Adds up how long the robot spends in each stage of a cycle, so the slowest stage is easy to see. */
public final class CycleTimer {
    public static final String FIND = "find";
    public static final String DRIVE = "drive";
    public static final String INTAKE = "intake";
    public static final String RETURN = "return";
    public static final String SHOOT = "shoot";
    private static final String[] STAGES = {FIND, DRIVE, INTAKE, RETURN, SHOOT};

    private final double[] seconds = new double[STAGES.length];
    private int current = -1;
    private double since;

    /** The stage for what the robot is doing. Earlier arguments win when several are true. */
    public static String stageFor(boolean shooting, boolean intaking, boolean looking, boolean carrying) {
        if (shooting) {
            return SHOOT;
        }
        if (intaking) {
            return INTAKE;
        }
        if (looking) {
            return FIND;
        }
        return carrying ? RETURN : DRIVE;
    }

    /** Call every loop. The time since the last call goes to the stage given then. */
    public void update(String stage, double now) {
        int next = Arrays.asList(STAGES).indexOf(stage);
        if (next < 0) {
            throw new IllegalArgumentException("not a stage: " + stage);
        }
        if (current >= 0) {
            seconds[current] += now - since;
        }
        current = next;
        since = now;
    }

    public double seconds(String stage) {
        return seconds[Arrays.asList(STAGES).indexOf(stage)];
    }

    /** The stage with the most time, or "none" before any time has passed. */
    public String slowest() {
        int slowest = 0;
        for (int i = 1; i < STAGES.length; i++) {
            slowest = seconds[i] > seconds[slowest] ? i : slowest;
        }
        return seconds[slowest] > 0 ? STAGES[slowest] : "none";
    }

    public String summary() {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < STAGES.length; i++) {
            text.append(String.format(Locale.US, "%s%s %.1f", i == 0 ? "" : ", ", STAGES[i], seconds[i]));
        }
        return text + " s; slowest: " + slowest();
    }
}
