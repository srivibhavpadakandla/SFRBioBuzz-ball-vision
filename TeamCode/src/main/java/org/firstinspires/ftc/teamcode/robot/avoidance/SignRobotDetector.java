package org.firstinspires.ftc.teamcode.robot.avoidance;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.opencv.core.RotatedRect;

import java.util.ArrayList;
import java.util.List;

/**
 * Everything the Logitech webcam looks for, in one camera feed: other robots by their ROBOT SIGNS,
 * and balls (POLLEN and NECTAR).
 *
 * <p>Robots: found by their ROBOT SIGNS. R401: every robot carries at least two, in its
 * alliance colour, at least 6.5 in wide and 2.5 in tall, on sides at least 90 degrees apart, so
 * one faces the camera from almost any angle.
 *
 * <p>A sign is a red or blue blob that is a wide rectangle: not round (POLLEN and NECTAR are
 * balls) and not a long thin strip (floor tape). Range comes from its width in the picture,
 * taking the rule's minimum width, so a bigger sign reads closer than it is.
 *
 * <p>Needs no training. It can be fooled by other red or blue rectangles in view; the tracker
 * drops sightings outside the field or inside field structures, and wants two in a row.
 */
public class SignRobotDetector {
    private final ColorBlobLocatorProcessor redSigns;
    private final ColorBlobLocatorProcessor blueSigns;
    private final ColorBlobLocatorProcessor yellowBalls;
    private VisionPortal portal;

    public SignRobotDetector(WebcamName camera) {
        redSigns = signFinder(ColorRange.RED);
        blueSigns = signFinder(ColorRange.BLUE);
        yellowBalls = signFinder(ColorRange.YELLOW);
        // One portal for everything this webcam looks for: two portals cannot share a camera.
        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new Size(AvoidanceConfig.IMAGE_WIDTH_PX, AvoidanceConfig.IMAGE_HEIGHT_PX))
                .addProcessors(redSigns, blueSigns, yellowBalls)
                .build();
    }

    private static ColorBlobLocatorProcessor signFinder(ColorRange colour) {
        return new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(colour)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setBlurSize(5)
                .setDrawContours(true)
                .build();
    }

    /** Frames per second the camera is delivering, or 0 before it streams. */
    public double fps() {
        return isStreaming() ? portal.getFps() : 0;
    }

    /**
     * Pixel-area limits are set for 640 px wide pictures. At another resolution a blob covers
     * fewer or more pixels, so areas are measured as if the picture were 640 wide.
     */
    static double areaAt640(double areaPx) {
        double scale = AvoidanceConfig.IMAGE_WIDTH_PX / 640.0;
        return areaPx / (scale * scale);
    }

    /** True once the camera is streaming. */
    public boolean isStreaming() {
        return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    /** The signs in the latest frame, relative to the camera. */
    public List<RobotSighting> sightings() {
        List<RobotSighting> out = new ArrayList<>();
        if (!isStreaming()) {
            return out;
        }
        addSigns(redSigns.getBlobs(), out);
        addSigns(blueSigns.getBlobs(), out);
        return out;
    }

    private static void addSigns(List<ColorBlobLocatorProcessor.Blob> blobs, List<RobotSighting> out) {
        double focalPx = (AvoidanceConfig.IMAGE_WIDTH_PX / 2.0)
                / Math.tan(Math.toRadians(AvoidanceConfig.CAMERA_HFOV_DEG / 2.0));
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (!looksLikeSign(areaAt640(blob.getContourArea()), blob.getAspectRatio(),
                    blob.getCircularity(), blob.getDensity())) {
                continue;
            }
            RotatedRect box = blob.getBoxFit();
            double widthPx = Math.max(box.size.width, box.size.height);
            RobotSighting sighting = fromPixels(box.center.x, widthPx, focalPx);
            if (sighting.rangeIn <= AvoidanceConfig.MAX_RANGE_IN) {
                out.add(sighting);
            }
        }
    }

    /**
     * Balls in the latest frame, relative to the camera: POLLEN (yellow) and NECTAR (red or blue,
     * the round blobs the sign test throws away).
     */
    public List<BallSighting> balls() {
        List<BallSighting> out = new ArrayList<>();
        if (!isStreaming()) {
            return out;
        }
        addBalls(yellowBalls.getBlobs(), false, false, out);
        addBalls(redSigns.getBlobs(), true, false, out);
        addBalls(blueSigns.getBlobs(), true, true, out);
        return out;
    }

    private static void addBalls(List<ColorBlobLocatorProcessor.Blob> blobs, boolean nectar, boolean blue,
                                 List<BallSighting> out) {
        double focalPx = (AvoidanceConfig.IMAGE_WIDTH_PX / 2.0)
                / Math.tan(Math.toRadians(AvoidanceConfig.CAMERA_HFOV_DEG / 2.0));
        double diameter = nectar ? AvoidanceConfig.NECTAR_DIAMETER_IN : AvoidanceConfig.POLLEN_DIAMETER_IN;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (!looksLikeBall(areaAt640(blob.getContourArea()), blob.getAspectRatio(), blob.getCircularity())) {
                continue;
            }
            RotatedRect box = blob.getBoxFit();
            double widthPx = Math.max(box.size.width, box.size.height);
            RobotSighting where = fromPixels(box.center.x, widthPx, focalPx, diameter);
            if (where.rangeIn <= AvoidanceConfig.MAX_RANGE_IN) {
                out.add(new BallSighting(where, nectar, blue));
            }
        }
    }

    static boolean looksLikeBall(double areaPx, double aspect, double circularity) {
        return areaPx >= AvoidanceConfig.BALL_MIN_AREA_PX
                && aspect <= AvoidanceConfig.BALL_MAX_ASPECT
                && circularity >= AvoidanceConfig.BALL_MIN_CIRCULARITY;
    }

    /** The shape test, kept apart so it can be checked without a camera. */
    static boolean looksLikeSign(double areaPx, double aspect, double circularity, double density) {
        return areaPx >= AvoidanceConfig.SIGN_MIN_AREA_PX
                && aspect >= AvoidanceConfig.SIGN_MIN_ASPECT
                && aspect <= AvoidanceConfig.SIGN_MAX_ASPECT
                && circularity <= AvoidanceConfig.SIGN_MAX_CIRCULARITY
                && density >= AvoidanceConfig.SIGN_MIN_DENSITY;
    }

    /** Pinhole camera: a sign's centre column gives its bearing, its width in pixels its range. */
    static RobotSighting fromPixels(double centerXPx, double widthPx, double focalPx) {
        return fromPixels(centerXPx, widthPx, focalPx, AvoidanceConfig.SIGN_WIDTH_IN);
    }

    /** The same for anything of known width, such as a ball. */
    static RobotSighting fromPixels(double centerXPx, double widthPx, double focalPx, double realWidthIn) {
        double offset = centerXPx - AvoidanceConfig.IMAGE_WIDTH_PX / 2.0;
        double bearing = -Math.atan2(offset, focalPx); // right of centre is a negative (rightward) bearing
        double alongAxis = realWidthIn * focalPx / Math.max(1.0, widthPx);
        return new RobotSighting(bearing, alongAxis / Math.cos(bearing));
    }

    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}
