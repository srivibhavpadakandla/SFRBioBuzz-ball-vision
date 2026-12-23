package org.firstinspires.ftc.teamcode.robot;

import android.content.res.AssetManager;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.Size;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;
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

//HEY experimental class
/**
 * Finds the POLLEN with the Logitech webcam and gives the nearest one's angle and rough distance; getPollenSeen()
 * gives those of all there are. A small trained model (assets/ball_model) finds the balls. It runs on the Control Hub.
 */
public class ElementVision implements VisionProcessor {
    private static final int IMAGE_WIDTH = 640;
    private static final int IMAGE_HEIGHT = 480;
    private static final double HORIZONTAL_FOV_DEGREES = 48.8; // only used for a webcam the SDK has no lens numbers for
    private static final float MIN_CONFIDENCE = 0.45f;
    private static final double STALE_SECONDS = 0.5;
    private static final double MAX_DISTANCE_INCHES = 96; // a box so small it works out farther than this is not trusted
    private static final long LAST_CLOSE_WAIT_MILLISECONDS = 2000;
    private static final int MODEL_SIZE = 320; // the model takes a 320 x 320 picture
    private static final String[] COLOR_NAMES = {"Yellow", "Red", "Blue"}; // the model's Pollen, RedNectar, BlueNectar
    private static final double[] DIAMETER_INCHES = {2.8, 3.6, 3.6};        // POLLEN is smaller than NECTAR
    /** Our intake cannot take NECTAR: only POLLEN is offered as the ball to go after. NECTAR is still boxed. */
    static final boolean POLLEN_ONLY = true;
    static final boolean AVOID_NECTAR = true; // skip pollen with a nectar ball in the way
    // A nectar ball closer than this to the straight line to a pollen ball could end up in front of the intake and
    // keep pollen out. One further aside is only nudged by the robot's corner.
    static final double NECTAR_CLEARANCE_INCHES = 8;
    private static final int POLLEN = 0;

    private final Interpreter model;
    private final ByteBuffer modelInput = ByteBuffer.allocateDirect(MODEL_SIZE * MODEL_SIZE * 3).order(ByteOrder.nativeOrder());
    private final byte[] pixels = new byte[MODEL_SIZE * MODEL_SIZE * 3];
    private final float[][][] boxes = new float[1][20][4]; // each is top, left, bottom, right, from 0 to 1
    private final float[][] classes = new float[1][20];
    private final float[][] scores = new float[1][20];
    private final Map<Integer, Object> modelOutputs = new HashMap<>();
    private final Mat rgb = new Mat();
    private final Mat small = new Mat();
    private final Paint paint = new Paint();
    private VisionPortal visionPortal;
    private boolean closed = false; // only read or written while holding the model's lock
    private boolean modelErrorLogged = false;
    private static volatile Thread lastClose; // the camera of the OpMode before this one, still shutting

    private double focalLengthPixels;
    private double centerX;
    private volatile Picture latest; // from the camera's thread

    private boolean autoFinding = false;
    private boolean targetVisible = false;
    private double elementAngleDegrees = Double.NaN;
    private double elementDistanceInches = Double.NaN;
    private double pictureSeconds = Double.NaN;
    private double nextPictureSeconds = Double.NaN;
    private String detectedColor = "None";
    private List<double[]> pollenSeen = Collections.emptyList();
    private List<double[]> nectarSeen = Collections.emptyList();

    /** What the model found in one picture, handed over in one piece so that it all belongs together. */
    private static final class Picture {
        final List<double[]> pollen; // {angle, distance, color, box index} each
        final List<double[]> nectar; // {angle, distance} each
        final double[] nearest; // the pollen to offer as the ball to go after, or null
        final long takenNanos;
        final long doneNanos = System.nanoTime();

        Picture(List<double[]> pollen, List<double[]> nectar, long takenNanos) {
            this.pollen = pollen;
            this.nectar = nectar;
            nearest = nearestClear(pollen, AVOID_NECTAR ? nectar : Collections.emptyList());
            this.takenNanos = takenNanos;
        }
    }

    public ElementVision(WebcamName logitech) {
        waitForLastClose();
        model = new Interpreter(readModel(), new Interpreter.Options().setNumThreads(2));
        modelOutputs.put(outputNamed(":1"), scores);
        modelOutputs.put(outputNamed(":2"), classes);
        modelOutputs.put(outputNamed(":3"), boxes);
        paint.setStyle(Paint.Style.STROKE);

        visionPortal = new VisionPortal.Builder()
                .setCamera(logitech)
                .setCameraResolution(new Size(IMAGE_WIDTH, IMAGE_HEIGHT))
                .addProcessor(this)
                .build();
        visionPortal.setProcessorEnabled(this, false); // the model only runs while looking for a ball
    }

    public void beginAutoFind() {
        autoFinding = true;
        latest = null;
        visionPortal.setProcessorEnabled(this, true);
    }

    // Call repeatedly while looking for a ball.
    public void update() {
        Picture picture = latest;
        pollenSeen = picture == null ? Collections.emptyList() : picture.pollen;
        nectarSeen = picture == null ? Collections.emptyList() : picture.nectar;
        pictureSeconds = picture == null ? Double.NaN : picture.takenNanos / 1e9;
        nextPictureSeconds = picture == null ? Double.NaN : picture.doneNanos / 1e9; // it goes straight on
        double[] nearest = picture == null ? null : picture.nearest;
        targetVisible = autoFinding && nearest != null && (System.nanoTime() - picture.doneNanos) / 1e9 < STALE_SECONDS;
        elementAngleDegrees = targetVisible ? nearest[0] : Double.NaN;
        elementDistanceInches = targetVisible ? nearest[1] : Double.NaN;
        detectedColor = targetVisible ? COLOR_NAMES[(int) nearest[2]] : "None";
    }

    public boolean elementDetected() {
        return targetVisible;
    }

    public String getElementColor() {
        return detectedColor;
    }

    /** Degrees from straight ahead. Positive: the ball is to the right. NaN if there's no ball. */
    public double getElementDeltaX() {
        return elementAngleDegrees;
    }

    /** From the camera to the ball, worked out from how big the ball looks. NaN if there's no ball. */
    public double getElementDistanceInches() {
        return elementDistanceInches;
    }

    /** All the pollen in the last picture, each {angle, distance} as the two above, also what has nectar in the way. */
    public List<double[]> getPollenSeen() {
        return new ArrayList<>(pollenSeen);
    }

    /**
     * When the picture all this is from was taken, ball or no ball, in seconds on the System.nanoTime() clock.
     * The model needs a while for each, so a robot that is turning points somewhere else by now. NaN if there
     * is none yet.
     */
    public double getPictureSeconds() {
        return pictureSeconds;
    }

    /** The same for the picture the model is busy with now. */
    public double getNextPictureSeconds() {
        return nextPictureSeconds;
    }

    /**
     * Saves the camera's next full picture (no boxes drawn) for training, as
     * /sdcard/VisionPortal-ball-TIME.png. Returns false if the camera is not open.
     */
    public boolean savePhoto() {
        VisionPortal portal = visionPortal;
        if (portal == null) {
            return false;
        }
        portal.saveNextFrameRaw("ball-" + System.currentTimeMillis());
        return true;
    }

    public void stopAutoFind() {
        autoFinding = false;
        visionPortal.setProcessorEnabled(this, false);
        update();
    }

    // Call when the OpMode is finished with this camera. Returns at once and shuts down in the background:
    // closing a webcam can take over a second, and a stop() that slow is reported as "stuck in stop()".
    public void close() {
        autoFinding = false;
        targetVisible = false;
        VisionPortal portal = visionPortal;
        visionPortal = null;
        if (portal == null) {
            return;
        }
        Thread closer = new Thread(() -> {
            try {
                portal.close();
            } catch (RuntimeException e) {
                RobotLog.ee("ElementVision", e, "closing the camera failed"); // uncaught, it would crash the app
            }
            synchronized (model) { // never while the model is in the middle of a frame
                closed = true;
                model.close();
            }
        }, "ElementVision close");
        closer.setDaemon(true);
        lastClose = closer;
        closer.start();
    }

    /** The webcam cannot be opened again while the OpMode before this one is still shutting it. */
    private static void waitForLastClose() {
        Thread closing = lastClose;
        if (closing == null) {
            return;
        }
        try {
            closing.join(LAST_CLOSE_WAIT_MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    // ---- the camera calls these on its own thread ----

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        boolean hasLensNumbers = calibration != null && !calibration.isFake() && calibration.focalLengthX > 0;
        focalLengthPixels = hasLensNumbers ? calibration.focalLengthX
                : (width / 2.0) / Math.tan(Math.toRadians(HORIZONTAL_FOV_DEGREES / 2.0));
        centerX = hasLensNumbers ? calibration.principalPointX : width / 2.0;
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        List<float[]> seenBoxes = new ArrayList<>();
        synchronized (model) {
            if (closed) {
                return seenBoxes;
            }
            try {
                latest = lookAt(frame, seenBoxes, captureTimeNanos);
            } catch (RuntimeException e) {
                latest = null; // an error thrown from here would stop the OpMode
                if (!modelErrorLogged) {
                    modelErrorLogged = true;
                    RobotLog.ee("ElementVision", e, "the ball model failed on a frame");
                }
            }
        }
        return seenBoxes; // handed to onDrawFrame
    }

    /** Also fills seenBoxes with every ball's box, the nearest ball's first. */
    private Picture lookAt(Mat frame, List<float[]> seenBoxes, long takenNanos) {
        if (frame.channels() == 4) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
        } else {
            frame.copyTo(rgb);
        }
        Imgproc.resize(rgb, small, new org.opencv.core.Size(MODEL_SIZE, MODEL_SIZE));
        small.get(0, 0, pixels);
        modelInput.rewind();
        modelInput.put(pixels).rewind();
        model.runForMultipleInputsOutputs(new Object[] {modelInput}, modelOutputs);

        List<double[]> pollen = new ArrayList<>();
        List<double[]> nectar = new ArrayList<>();
        for (int i = 0; i < scores[0].length; i++) {
            int color = Math.round(classes[0][i]);
            if (scores[0][i] < MIN_CONFIDENCE || color < 0 || color >= COLOR_NAMES.length) {
                continue;
            }
            float[] box = boxes[0][i];
            double middleX = (box[1] + box[3]) / 2.0 * frame.cols();
            // The larger of width and height, in case part of the ball is hidden
            double sizePixels = Math.max((box[3] - box[1]) * frame.cols(), (box[2] - box[0]) * frame.rows());
            double distance = distanceInches(DIAMETER_INCHES[color], sizePixels, focalLengthPixels);
            if (!isBelievable(distance)) {
                continue;
            }
            seenBoxes.add(box.clone());
            double angle = angleDegrees(middleX, centerX, focalLengthPixels);
            if (POLLEN_ONLY && color != POLLEN) {
                nectar.add(new double[] {angle, distance});
            } else {
                pollen.add(new double[] {angle, distance, color, seenBoxes.size() - 1});
            }
        }
        Picture picture = new Picture(pollen, nectar, takenNanos);
        if (picture.nearest == null) {
            seenBoxes.add(0, new float[4]); // nothing to drive to: no box is pink
        } else {
            Collections.swap(seenBoxes, 0, (int) picture.nearest[3]);
        }
        return picture;
    }

    /** The nearest pollen with no nectar in the way of driving straight to it, or null. */
    static double[] nearestClear(List<double[]> pollen, List<double[]> nectar) {
        double[] best = null;
        for (double[] p : pollen) {
            if (best != null && p[1] >= best[1]) {
                continue;
            }
            boolean blocked = false;
            for (double[] n : nectar) {
                if (isInTheWay(p[0], p[1], n[0], n[1])) {
                    blocked = true;
                    break;
                }
            }
            if (!blocked) {
                best = p;
            }
        }
        return best;
    }

    /**
     * True if a nectar ball is in the strip the robot drives through on its way straight to a pollen ball.
     * Angles are degrees right of straight ahead; distances are inches ahead of the camera.
     */
    public static boolean isInTheWay(double pollenAngle, double pollenAhead, double nectarAngle, double nectarAhead) {
        double px = pollenAhead;
        double py = pollenAhead * Math.tan(Math.toRadians(pollenAngle));
        double nx = nectarAhead;
        double ny = nectarAhead * Math.tan(Math.toRadians(nectarAngle));
        double length = Math.hypot(px, py);
        double along = (nx * px + ny * py) / length; // how far along the way to the pollen
        if (along < 0 || along > length + NECTAR_CLEARANCE_INCHES) {
            return false;
        }
        double sideways = Math.abs(nx * py - ny * px) / length;
        return sideways < NECTAR_CLEARANCE_INCHES;
    }

    /** Nectar balls in the last frame, each {degrees right of straight ahead, inches ahead of the camera}. */
    public List<double[]> getNectarSeen() {
        return new ArrayList<>(nectarSeen);
    }

    /** Nectar balls in the last frame. Our robot can't take them in, so it steers clear. */
    public int getNectarCount() {
        return nectarSeen.size();
    }

    static double angleDegrees(double x, double centerX, double focalLengthPixels) {
        return Math.toDegrees(Math.atan((x - centerX) / focalLengthPixels));
    }

    /** False for a box too small to trust, which includes an empty one (that works out infinitely far). */
    static boolean isBelievable(double distanceInches) {
        return distanceInches > 0 && distanceInches <= MAX_DISTANCE_INCHES;
    }

    /** A ball that looks half as big is twice as far away. */
    static double distanceInches(double diameterInches, double sizePixels, double focalLengthPixels) {
        return diameterInches * focalLengthPixels / sizePixels;
    }

    /** Draws a box on every ball in the camera preview. The nearest one with no nectar in the way is pink, the rest green. */
    @Override
    public void onDrawFrame(Canvas canvas, int width, int height, float scale, float density, Object context) {
        if (!(context instanceof List)) {
            return;
        }
        List<?> seenBoxes = (List<?>) context;
        paint.setStrokeWidth(3 * density);
        for (int i = 0; i < seenBoxes.size(); i++) {
            float[] box = (float[]) seenBoxes.get(i);
            paint.setColor(i == 0 ? Color.MAGENTA : Color.GREEN);
            canvas.drawRect(box[1] * width, box[0] * height, box[3] * width, box[2] * height, paint);
        }
    }

    private int outputNamed(String ending) {
        for (int i = 0; i < model.getOutputTensorCount(); i++) {
            if (model.getOutputTensor(i).name().endsWith(ending)) {
                return i;
            }
        }
        throw new IllegalStateException("The ball model has no output ending in " + ending);
    }

    private static ByteBuffer readModel() {
        AssetManager assets = AppUtil.getDefContext().getAssets();
        try (InputStream in = assets.open("ball_model/model.tflite"); ByteArrayOutputStream out = new ByteArrayOutputStream()) {
            byte[] chunk = new byte[16384];
            for (int read = in.read(chunk); read != -1; read = in.read(chunk)) {
                out.write(chunk, 0, read);
            }
            ByteBuffer buffer = ByteBuffer.allocateDirect(out.size()).order(ByteOrder.nativeOrder());
            buffer.put(out.toByteArray()).rewind();
            return buffer;
        } catch (IOException e) {
            throw new IllegalStateException("Can't read assets/ball_model/model.tflite", e);
        }
    }
}
