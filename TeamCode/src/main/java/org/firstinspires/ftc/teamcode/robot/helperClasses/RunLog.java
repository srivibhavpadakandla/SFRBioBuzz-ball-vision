package org.firstinspires.ftc.teamcode.robot.helperClasses;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.util.Locale;

/**
 * Writes what happened during a run to a spreadsheet file on the robot.
 * The file is created on the first event. A full disk stops the log, never the robot.
 */
public final class RunLog {
    private final File file;
    private final long startedAt = System.nanoTime();
    private Writer writer;
    private String problem;

    /** @param file where to save, or null to keep no log */
    public RunLog(File file) {
        this.file = file;
    }

    /** A file in the FIRST folder on the Control Hub, or null in the simulator, which has no such folder. */
    public static File onRobot(String path) {
        try {
            return new File(AppUtil.FIRST_FOLDER, path);
        } catch (LinkageError e) { // AppUtil needs Android
            return null;
        }
    }

    /** Adds one line: seconds since the run started, what happened, where, and any detail. */
    public void add(String event, double x, double y, String detail) {
        if (file == null || problem != null) {
            return;
        }
        try {
            if (writer == null) {
                open();
            }
            writer.write(line((System.nanoTime() - startedAt) / 1e9, event, x, y, detail));
        } catch (IOException e) {
            problem = "log stopped: " + e.getMessage();
        }
    }

    /** Why the log isn't being saved, or null if it's fine. */
    public String getProblem() {
        return problem;
    }

    public void close() {
        if (writer == null) {
            return;
        }
        try {
            writer.close();
        } catch (IOException e) {
            problem = "log not finished: " + e.getMessage();
        }
        writer = null;
    }

    private void open() throws IOException {
        File folder = file.getParentFile();
        if (!folder.isDirectory() && !folder.mkdirs()) {
            throw new IOException("can't create " + folder);
        }
        writer = new BufferedWriter(new FileWriter(file));
        writer.write("seconds,event,x,y,detail\n");
    }

    static String line(double seconds, String event, double x, double y, String detail) {
        return String.format(Locale.US, "%.2f,%s,%.1f,%.1f,\"%s\"\n",
                seconds, event, x, y, detail.replace("\"", "'"));
    }
}
