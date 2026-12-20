package org.firstinspires.ftc.teamcode.tests;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.List;

/** Average, 95th percentile and worst of the last few hundred loop times (milliseconds). */
public class LoopStats {
    private final int window;
    private final Deque<Double> times = new ArrayDeque<>();

    public LoopStats(int window) {
        this.window = window;
    }

    public void add(double ms) {
        times.addLast(ms);
        while (times.size() > window) {
            times.removeFirst();
        }
    }

    public void clear() {
        times.clear();
    }

    public int count() {
        return times.size();
    }

    public double average() {
        double sum = 0;
        for (double t : times) {
            sum += t;
        }
        return times.isEmpty() ? 0 : sum / times.size();
    }

    /** The time 95% of loops beat. */
    public double p95() {
        if (times.isEmpty()) {
            return 0;
        }
        List<Double> sorted = new ArrayList<>(times);
        Collections.sort(sorted);
        int i = (int) Math.ceil(0.95 * sorted.size()) - 1;
        return sorted.get(Math.max(0, i));
    }

    public double worst() {
        double worst = 0;
        for (double t : times) {
            worst = Math.max(worst, t);
        }
        return worst;
    }
}
