package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.io.File;

/** Saves a test's results on the Control Hub, in FIRST/results. pull_from_robot.sh copies them off. */
public final class ResultLog {
    private final File file;
    private final RunLog log;

    public ResultLog(String testName) {
        file = RunLog.onRobot("results/" + testName + "_" + System.currentTimeMillis() + ".csv");
        log = new RunLog(file);
    }

    public void add(String event, String detail) {
        log.add(event, 0, 0, detail);
    }

    public String getStatus() {
        if (file == null) {
            return "not saved: there is no Control Hub here";
        }
        return log.getProblem() == null ? "saved in FIRST/results on the Control Hub" : log.getProblem();
    }

    public void close() {
        log.close();
    }
}
