package org.firstinspires.ftc.teamcode.robot.fsd;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Writes what the robot saw and what the driver did, 20 times a second, to a CSV file on the
 * Control Hub. These files are the training data for the network. Pull them off with:
 * {@code adb pull /sdcard/FIRST/fsd_logs}
 *
 * <p>Each row: time, who was driving, the {@link Features}, the driver's sticks and buttons, and
 * what the network would have done (empty when no network is loaded). A write error turns the
 * logger off rather than stop the robot.
 */
public class DriveLogger {
    public static final String DEFAULT_DIR = "/sdcard/FIRST/fsd_logs";
    private static final double ROW_EVERY_S = 0.05;
    private static final int FLUSH_EVERY_ROWS = 40;

    /** Who was driving this row. Only DRIVER rows teach the network. */
    public enum Mode { DRIVER, IDLE, SCRIPTED, NETWORK }

    private BufferedWriter out;
    private String problem = "";
    private String fileName = "";
    private double lastRowS = -1;
    private int rows;

    public DriveLogger(String dir, String opModeName) {
        try {
            File folder = new File(dir);
            if (!folder.isDirectory() && !folder.mkdirs()) {
                throw new IOException("cannot make " + dir);
            }
            String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
            File file = new File(folder, opModeName.replaceAll("[^A-Za-z0-9]", "") + "_" + stamp + ".csv");
            fileName = file.getName();
            out = new BufferedWriter(new FileWriter(file));
            out.write(header());
            out.newLine();
        } catch (IOException | RuntimeException e) {
            fail(e);
        }
    }

    public static String header() {
        StringBuilder sb = new StringBuilder("t,mode,version");
        for (int i = 0; i < Features.SIZE; i++) {
            sb.append(",f").append(i);
        }
        sb.append(",axial,lateral,yaw,intake,shoot,ramp,net_dx,net_dy,net_dh,net_intake,net_shoot,net_ramp");
        return sb.toString();
    }

    /**
     * Adds a row if 0.05 s have passed since the last one.
     *
     * @param network what the network would do, {dx, dy, dh, intake, shoot, ramp}, or null
     */
    public void log(double nowS, Mode mode, double[] features, double axial, double lateral, double yaw,
                    boolean intake, boolean shoot, boolean ramp, double[] network) {
        if (out == null || (lastRowS >= 0 && nowS - lastRowS < ROW_EVERY_S)) {
            return;
        }
        lastRowS = nowS;
        StringBuilder sb = new StringBuilder(512);
        sb.append(String.format(Locale.US, "%.3f", nowS)).append(',').append(mode.name())
                .append(',').append(Features.VERSION);
        for (double f : features) {
            sb.append(',').append(String.format(Locale.US, "%.4f", f));
        }
        sb.append(String.format(Locale.US, ",%.3f,%.3f,%.3f,%d,%d,%d", axial, lateral, yaw,
                intake ? 1 : 0, shoot ? 1 : 0, ramp ? 1 : 0));
        for (int i = 0; i < MlpPolicy.OUTPUTS; i++) {
            sb.append(',');
            if (network != null) {
                sb.append(String.format(Locale.US, "%.4f", network[i]));
            }
        }
        try {
            out.write(sb.toString());
            out.newLine();
            if (++rows % FLUSH_EVERY_ROWS == 0) {
                out.flush();
            }
        } catch (IOException e) {
            fail(e);
        }
    }

    public void close() {
        if (out == null) {
            return;
        }
        try {
            out.close();
        } catch (IOException e) {
            fail(e);
        }
        out = null;
    }

    private void fail(Exception e) {
        problem = e.getClass().getSimpleName() + ": " + e.getMessage();
        if (out != null) {
            try {
                out.close();
            } catch (IOException ignored) {
                // already failing; the first error is the one reported
            }
        }
        out = null;
    }

    public boolean isOn() {
        return out != null;
    }

    public String status() {
        return isOn() ? String.format(Locale.US, "%s, %d rows", fileName, rows) : "OFF, " + problem;
    }
}
