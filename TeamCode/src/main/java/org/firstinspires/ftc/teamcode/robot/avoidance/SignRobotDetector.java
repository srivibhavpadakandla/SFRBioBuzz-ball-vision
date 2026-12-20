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
 * Finds other robots by their ROBOT SIGNS. R401: every robot carries at least two, in its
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
    private VisionPortal portal;

    public SignRobotDetector(WebcamName camera) {
        redSigns = signFinder(ColorRange.RED);
        blueSigns = signFinder(ColorRange.BLUE);
        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new Size(AvoidanceConfig.IMAGE_WIDTH_PX, AvoidanceConfig.IMAGE_HEIGHT_PX))
                .addProcessors(redSigns, blueSigns)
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
            if (!looksLikeSign(blob.getContourArea(), blob.getAspectRatio(),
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
        double offset = centerXPx - AvoidanceConfig.IMAGE_WIDTH_PX / 2.0;
        double bearing = -Math.atan2(offset, focalPx); // right of centre is a negative (rightward) bearing
        double alongAxis = AvoidanceConfig.SIGN_WIDTH_IN * focalPx / Math.max(1.0, widthPx);
        return new RobotSighting(bearing, alongAxis / Math.cos(bearing));
    }

    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}
