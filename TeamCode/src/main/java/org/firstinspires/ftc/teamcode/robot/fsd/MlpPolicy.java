package org.firstinspires.ftc.teamcode.robot.fsd;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.Reader;
import java.io.StringReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Scanner;

/**
 * The trained network, run on the Control Hub. A small multilayer perceptron: it reads the
 * {@link Features} and gives {dx, dy, dh, intake, shoot, ramp} in the red frame. It takes well under a
 * millisecond, so it does not slow the loop.
 *
 * <p>The weights come from {@code tools/fsd/train.py}, copied to the hub with:
 * {@code adb push model.txt /sdcard/FIRST/fsd/model.txt}
 *
 * <p>File format, whitespace separated: {@code fsd-mlp 1 <featureVersion> <inputs> <layers>},
 * then for each layer {@code <outputs> <inputs>}, its weights row by row, and its biases.
 * Hidden layers use ReLU; the last layer is linear.
 */
public final class MlpPolicy {
    public static final String DEFAULT_PATH = "/sdcard/FIRST/fsd/model.txt";
    public static final int OUTPUTS = 6;
    private static final String MAGIC = "fsd-mlp";
    private static final int FORMAT = 1;

    private final List<double[][]> weights;
    private final List<double[]> biases;

    private MlpPolicy(List<double[][]> weights, List<double[]> biases) {
        this.weights = weights;
        this.biases = biases;
    }

    public static MlpPolicy load(String path) throws IOException {
        File file = new File(path);
        if (!file.isFile()) {
            throw new FileNotFoundException("no model at " + path);
        }
        try (Reader r = new FileReader(file)) {
            return parse(r);
        }
    }

    public static MlpPolicy parse(String text) throws IOException {
        return parse(new StringReader(text));
    }

    private static MlpPolicy parse(Reader reader) throws IOException {
        Scanner in = new Scanner(reader).useLocale(Locale.US);
        try {
            if (!MAGIC.equals(in.next()) || in.nextInt() != FORMAT) {
                throw new IOException("not an fsd-mlp v" + FORMAT + " file");
            }
            int featureVersion = in.nextInt();
            if (featureVersion != Features.VERSION) {
                throw new IOException("model was trained on features v" + featureVersion
                        + ", this code makes v" + Features.VERSION + ": retrain it");
            }
            int expectIn = in.nextInt();
            if (expectIn != Features.SIZE) {
                throw new IOException("model reads " + expectIn + " features, this code makes " + Features.SIZE);
            }
            int layers = in.nextInt();
            List<double[][]> ws = new ArrayList<>();
            List<double[]> bs = new ArrayList<>();
            int prev = expectIn;
            for (int l = 0; l < layers; l++) {
                int rows = in.nextInt();
                int cols = in.nextInt();
                if (cols != prev) {
                    throw new IOException("layer " + l + " expects " + cols + " inputs, gets " + prev);
                }
                double[][] w = new double[rows][cols];
                for (int i = 0; i < rows; i++) {
                    for (int j = 0; j < cols; j++) {
                        w[i][j] = in.nextDouble();
                    }
                }
                double[] b = new double[rows];
                for (int i = 0; i < rows; i++) {
                    b[i] = in.nextDouble();
                }
                ws.add(w);
                bs.add(b);
                prev = rows;
            }
            if (prev != OUTPUTS) {
                throw new IOException("model gives " + prev + " outputs, needs " + OUTPUTS);
            }
            return new MlpPolicy(ws, bs);
        } catch (java.util.NoSuchElementException e) {
            throw new IOException("model file is cut short or has a bad number", e);
        }
    }

    /** Raw outputs: {dx, dy, dh, intakeLogit, shootLogit, rampLogit}, red frame, scaled. */
    public double[] run(double[] features) {
        double[] a = features;
        for (int l = 0; l < weights.size(); l++) {
            double[][] w = weights.get(l);
            double[] b = biases.get(l);
            double[] z = new double[w.length];
            boolean hidden = l < weights.size() - 1;
            for (int i = 0; i < w.length; i++) {
                double s = b[i];
                for (int j = 0; j < a.length; j++) {
                    s += w[i][j] * a[j];
                }
                z[i] = hidden ? Math.max(0, s) : s;
            }
            a = z;
        }
        return a;
    }

    /** The outputs as an action on the real field (mirrored back for blue). */
    public static DriveAction toAction(WorldState w, double[] out) {
        double flip = w.blue ? -1 : 1;
        double dx = flip * out[0] * DriveAction.MOVE_SCALE_IN;
        double dy = out[1] * DriveAction.MOVE_SCALE_IN;
        double dh = flip * out[2] * Math.PI;
        return new DriveAction(w.x + dx, w.y + dy, w.heading + dh,
                out[3] > 0, out[4] > 0, out[5] > 0, "network"); // logit > 0 means probability > 0.5
    }
}
