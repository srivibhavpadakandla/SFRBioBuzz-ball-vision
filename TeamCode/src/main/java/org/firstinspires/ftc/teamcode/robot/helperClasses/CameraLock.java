package org.firstinspires.ftc.teamcode.robot.helperClasses;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.concurrent.TimeUnit;

/**
 * Fixes the webcam's exposure, gain and white balance so ball colours look the same all match.
 * Call update() every loop: the camera needs a short pause between switching to manual and setting values.
 */
public final class CameraLock {
    private static final long PAUSE_NANOS = 60_000_000L;

    private final VisionPortal portal;
    private boolean manual = false;
    private boolean finished = false;
    private long switchedAt;
    private String status = "automatic";

    public CameraLock(VisionPortal portal) {
        this.portal = portal;
    }

    /** Applies the values again. Call after changing them. */
    public void restart() {
        finished = false;
    }

    public String getStatus() {
        return status;
    }

    public void update(int exposureMs, int gain, int whiteBalance) {
        if (finished || portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        WhiteBalanceControl white = portal.getCameraControl(WhiteBalanceControl.class);
        if (!manual) {
            exposure.setMode(ExposureControl.Mode.Manual);
            white.setMode(WhiteBalanceControl.Mode.MANUAL);
            manual = true;
            switchedAt = System.nanoTime();
            return;
        }
        if (System.nanoTime() - switchedAt < PAUSE_NANOS) {
            return;
        }
        GainControl gains = portal.getCameraControl(GainControl.class);
        boolean exposureSet = exposure.setExposure(limit(exposureMs, Math.max(1, exposure.getMinExposure(TimeUnit.MILLISECONDS)),
                exposure.getMaxExposure(TimeUnit.MILLISECONDS)), TimeUnit.MILLISECONDS);
        boolean gainSet = gains.setGain((int) limit(gain, gains.getMinGain(), gains.getMaxGain()));
        boolean whiteSet = white.setWhiteBalanceTemperature((int) limit(whiteBalance,
                white.getMinWhiteBalanceTemperature(), white.getMaxWhiteBalanceTemperature()));
        finished = true;
        status = exposureSet && gainSet && whiteSet ? "locked"
                : "camera refused:" + (exposureSet ? "" : " exposure") + (gainSet ? "" : " gain")
                + (whiteSet ? "" : " white balance");
    }

    private static long limit(long value, long least, long most) {
        return Math.max(least, Math.min(most, value));
    }
}
