package org.firstinspires.ftc.teamcode.auto;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * What auto did and when: one line per step, with the time since start and how many balls the
 * counter thought were inside. Shown on the driver hub during and after auto, so the team can
 * see where the 30 seconds went.
 */
public class AutoTimeline {
    private final List<String> lines = new ArrayList<>();

    /** Records a step and returns its line. */
    public String mark(String what, double seconds, int balls) {
        String line = String.format(Locale.US, "%5.1f s  %-34s balls %d", seconds, what, balls);
        lines.add(line);
        return line;
    }

    public List<String> lines() {
        return Collections.unmodifiableList(lines);
    }

    /** The last few lines, oldest first, to fit the driver hub screen. */
    public List<String> last(int count) {
        return lines.subList(Math.max(0, lines.size() - count), lines.size());
    }
}
