package org.firstinspires.ftc.teamcode.robot.helperClasses;

import android.content.res.AssetManager;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.tensorflow.lite.DataType;
import org.tensorflow.lite.Interpreter;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Runs the trained ball detector on webcam frames, on the camera's own thread. */
public class BallDetector implements VisionProcessor {
    private static final int THREADS = 2; // leaves half the Control Hub's cores for driving
    private static final float LOWEST_CONFIDENCE = 0.2f;
    private static final double VIEW_USED = 0.85; // the edges cut balls in half
    private static final double MOST_CROP = 0.5;
    private static final long MOST_DELAY_NANOS = 1_000_000_000L;

    /** One ball in the picture. right, up and size are in focal lengths, from the lens centre. */
    public static final class Detection {
        public final String label;
        public final double confidence;
        public final double right;
        public final double up;
        public final double size;
        final float[] box; // top, left, bottom, right of the whole picture, from 0 to 1

        Detection(String label, double confidence, double right, double up, double size, float[] box) {
            this.label = label;
            this.confidence = confidence;
            this.right = right;
            this.up = up;
            this.size = size;
            this.box = box;
        }
    }

    /** Everything seen in one picture, and when that picture was taken (System.nanoTime). */
    public static final class Frame {
        public final List<Detection> detections;
        public final long takenAt;
        public final double processingMs;
        public final double delayMs; // from taking the picture to having its results

        Frame(List<Detection> detections, long takenAt, double processingMs, double delayMs) {
            this.detections = Collections.unmodifiableList(detections);
            this.takenAt = takenAt;
            this.processingMs = processingMs;
            this.delayMs = delayMs;
        }
    }

    private final Interpreter model;
    private final String[] labels;
    private final int inputWidth;
    private final int inputHeight;
    private final byte[] pixels;
    private final ByteBuffer input;
    private final Map<Integer, Object> outputs = new HashMap<>();
    private final float[][][] boxes;
    private final float[][] classes;
    private final float[][] scores;
    private final Mat rgb = new Mat();
    private final Mat small = new Mat();
    private final Paint paint = new Paint();

    private CameraCalibration calibration;
    private volatile boolean calibrated = false;
    private volatile boolean cameraClockWorks = true;
    private volatile Frame latest;
    private volatile String failure;
    private volatile double viewRight;
    private volatile double viewUp;
    private volatile double cropTop = 0;
    private boolean closed = false;

    /** @param folder assets folder holding model.tflite and labels.txt */
    public BallDetector(String folder) {
        try {
            AssetManager assets = AppUtil.getDefContext().getAssets();
            byte[] file = readAll(assets.open(folder + "/model.tflite"));
            labels = new String(readAll(assets.open(folder + "/labels.txt")), "UTF-8").trim().split("\\s+");
            ByteBuffer buffer = ByteBuffer.allocateDirect(file.length).order(ByteOrder.nativeOrder());
            buffer.put(file).rewind();
            model = new Interpreter(buffer, new Interpreter.Options().setNumThreads(THREADS));
        } catch (IOException e) {
            throw new IllegalStateException("Can't load the ball model from assets/" + folder, e);
        }

        int[] shape = model.getInputTensor(0).shape();
        if (model.getInputTensor(0).dataType() != DataType.UINT8 || shape.length != 4 || shape[3] != 3) {
            throw new IllegalStateException("The ball model must take 8-bit RGB pictures");
        }
        inputHeight = shape[1];
        inputWidth = shape[2];
        pixels = new byte[inputWidth * inputHeight * 3];
        input = ByteBuffer.allocateDirect(pixels.length).order(ByteOrder.nativeOrder());

        // Trained models name their outputs in one of two ways.
        // Newer: ":1" scores, ":2" classes, ":3" boxes. Older: "...PostProcess" boxes, ":1" classes, ":2" scores.
        boolean older = outputNamed("TFLite_Detection_PostProcess", false) >= 0;
        int boxesAt = outputNamed(older ? "PostProcess" : ":3", true);
        int[] boxShape = model.getOutputTensor(boxesAt).shape();
        if (boxShape.length != 3 || boxShape[2] != 4) {
            throw new IllegalStateException("The ball model's outputs aren't in an order this code knows");
        }
        boxes = new float[1][boxShape[1]][4];
        classes = new float[1][boxShape[1]];
        scores = new float[1][boxShape[1]];
        outputs.put(boxesAt, boxes);
        outputs.put(outputNamed(older ? ":1" : ":2", true), classes);
        outputs.put(outputNamed(older ? ":2" : ":1", true), scores);

        paint.setColor(Color.GREEN);
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(4);
    }

    /** The most recent picture's results, or null before the first one. */
    public Frame latest() {
        return latest;
    }

    /** False if the SDK has no lens calibration for this webcam and resolution. */
    public boolean isCalibrated() {
        return calibrated;
    }

    /** False if the camera's picture times can't be trusted, so arrival times are used instead. */
    public boolean usesCameraClock() {
        return cameraClockWorks;
    }

    /** Leaves out this part of the picture's top, from 0 to 0.5, so the rest gets more of the model's pixels. */
    public void setCropTop(double part) {
        cropTop = part;
    }

    /** True if a ball at {right, up} is well inside the picture. */
    public boolean canSee(double[] view) {
        return view != null && Math.abs(view[0]) < VIEW_USED * viewRight && Math.abs(view[1]) < VIEW_USED * viewUp;
    }

    /** Why the model stopped working, or null if it's fine. */
    public String getFailure() {
        return failure;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        this.calibration = calibration;
        calibrated = calibration != null && !calibration.isFake() && calibration.focalLengthX > 0;
        if (calibrated) {
            viewRight = width / 2.0 / calibration.focalLengthX;
            viewUp = height / 2.0 / calibration.focalLengthY;
        }
    }

    @Override
    public synchronized Object processFrame(Mat frame, long captureTimeNanos) {
        if (closed || failure != null) {
            return null;
        }
        try {
            return detect(frame, captureTimeNanos);
        } catch (RuntimeException e) {
            failure = "model stopped: " + e; // an error thrown from here would stop the whole OpMode
            return null;
        }
    }

    private Frame detect(Mat frame, long captureTimeNanos) {
        long started = System.nanoTime();
        long sinceCapture = started - captureTimeNanos;
        cameraClockWorks = sinceCapture >= 0 && sinceCapture < MOST_DELAY_NANOS;
        long takenAt = cameraClockWorks ? captureTimeNanos : started;

        if (frame.channels() == 4) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
        } else {
            frame.copyTo(rgb);
        }
        int firstRow = (int) Math.round(Math.max(0, Math.min(MOST_CROP, cropTop)) * rgb.rows());
        double cropped = (double) firstRow / rgb.rows();
        Mat used = firstRow > 0 ? rgb.submat(firstRow, rgb.rows(), 0, rgb.cols()) : rgb;
        Imgproc.resize(used, small, new Size(inputWidth, inputHeight), 0, 0, Imgproc.INTER_LINEAR);
        if (used != rgb) {
            used.release();
        }
        if (small.type() != CvType.CV_8UC3) {
            throw new IllegalStateException("Unexpected camera picture type " + small.type());
        }
        small.get(0, 0, pixels);
        input.rewind();
        input.put(pixels).rewind();
        model.runForMultipleInputsOutputs(new Object[] {input}, outputs);

        List<Detection> found = new ArrayList<>();
        for (int i = 0; i < scores[0].length; i++) {
            int label = Math.round(classes[0][i]);
            if (scores[0][i] < LOWEST_CONFIDENCE || label < 0 || label >= labels.length) {
                continue;
            }
            found.add(describe(labels[label], scores[0][i], uncropped(boxes[0][i], cropped), frame));
        }
        long finished = System.nanoTime();
        Frame result = new Frame(found, takenAt, (finished - started) / 1e6, (finished - takenAt) / 1e6);
        latest = result;
        return result;
    }

    private Detection describe(String label, double confidence, float[] box, Mat frame) {
        if (!calibrated) {
            return new Detection(label, confidence, Double.NaN, Double.NaN, Double.NaN, box);
        }
        double x = (box[1] + box[3]) / 2.0 * frame.cols();
        double y = (box[0] + box[2]) / 2.0 * frame.rows();
        double wide = (box[3] - box[1]) * frame.cols() / calibration.focalLengthX;
        double tall = (box[2] - box[0]) * frame.rows() / calibration.focalLengthY;
        return new Detection(label, confidence,
                (x - calibration.principalPointX) / calibration.focalLengthX,
                (calibration.principalPointY - y) / calibration.focalLengthY,
                Math.max(wide, tall), box); // the larger one, in case the ball is partly hidden
    }

    /** Turns a box found in a picture with its top cut off back into a box in the whole picture. */
    static float[] uncropped(float[] box, double croppedTop) {
        float top = (float) croppedTop;
        return new float[] {top + box[0] * (1 - top), box[1], top + box[2] * (1 - top), box[3]};
    }

    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float scale, float density, Object context) {
        if (!(context instanceof Frame)) {
            return;
        }
        for (Detection seen : ((Frame) context).detections) {
            canvas.drawRect(seen.box[1] * width, seen.box[0] * height,
                    seen.box[3] * width, seen.box[2] * height, paint);
        }
    }

    /** Call only after the camera is closed. */
    public synchronized void close() {
        closed = true;
        model.close();
        rgb.release();
        small.release();
    }

    private int outputNamed(String ending, boolean required) {
        for (int i = 0; i < model.getOutputTensorCount(); i++) {
            if (model.getOutputTensor(i).name().endsWith(ending)) {
                return i;
            }
        }
        if (required) {
            throw new IllegalStateException("The ball model has no output ending in " + ending);
        }
        return -1;
    }

    private static byte[] readAll(InputStream stream) throws IOException {
        try (InputStream in = stream; ByteArrayOutputStream out = new ByteArrayOutputStream()) {
            byte[] chunk = new byte[16384];
            for (int read = in.read(chunk); read != -1; read = in.read(chunk)) {
                out.write(chunk, 0, read);
            }
            return out.toByteArray();
        }
    }
}
