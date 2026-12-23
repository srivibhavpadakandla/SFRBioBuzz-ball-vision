package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.ArrayList;
import java.util.List;

/** Counts tries that worked and tries that didn't, for the test OpModes' pass marks. */
public final class Tally {
    private final List<Boolean> results = new ArrayList<>();

    public void add(boolean succeeded) {
        results.add(succeeded);
    }

    public int attempts() {
        return results.size();
    }

    public int successes() {
        return successesIn(results);
    }

    /** How many of the most recent tries succeeded without a failure between them. */
    public int streak() {
        int streak = 0;
        for (int i = results.size() - 1; i >= 0 && results.get(i); i--) {
            streak++;
        }
        return streak;
    }

    /** True once there have been outOf tries and at least needed of the last outOf succeeded. */
    public boolean passes(int needed, int outOf) {
        if (results.size() < outOf) {
            return false;
        }
        return successesIn(results.subList(results.size() - outOf, results.size())) >= needed;
    }

    public String text(int needed, int outOf) {
        return String.format("%d of %d (pass mark: %d of the last %d, %s)", successes(), attempts(),
                needed, outOf, passes(needed, outOf) ? "MET" : "not met yet");
    }

    private static int successesIn(List<Boolean> some) {
        int count = 0;
        for (boolean succeeded : some) {
            count += succeeded ? 1 : 0;
        }
        return count;
    }
}
