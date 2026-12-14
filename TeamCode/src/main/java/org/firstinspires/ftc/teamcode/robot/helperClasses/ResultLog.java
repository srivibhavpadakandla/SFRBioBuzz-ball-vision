package org.firstinspires.ftc.teamcode.robot.helperClasses;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/** Saves a test's results on the Control Hub, in FIRST/results. pull_from_robot.sh copies them off. */
public final class ResultLog {
    private final RunLog log;

    public ResultLog(String testName) {
        log = new RunLog(new File(AppUtil.FIRST_FOLDER, "results/" + testName + "_" + System.currentTimeMillis() + ".csv"));
    }

    public void add(String event, String detail) {
        log.add(event, 0, 0, detail);
    }

    public String getStatus() {
        return log.getProblem() == null ? "saved in FIRST/results on the Control Hub" : log.getProblem();
    }

    public void close() {
        log.close();
    }
}
