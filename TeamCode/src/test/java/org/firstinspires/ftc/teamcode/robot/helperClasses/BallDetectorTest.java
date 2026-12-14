package org.firstinspires.ftc.teamcode.robot.helperClasses;

import static org.junit.Assert.assertArrayEquals;

import org.junit.Test;

public class BallDetectorTest {
    @Test
    public void boxFromACroppedPictureIsPutBackInTheWholePicture() {
        float[] box = {0.5f, 0.2f, 1f, 0.4f}; // top, left, bottom, right
        assertArrayEquals(box, BallDetector.uncropped(box, 0), 1e-6f);
        assertArrayEquals(new float[] {0.6f, 0.2f, 1f, 0.4f}, BallDetector.uncropped(box, 0.2), 1e-6f);
    }
}
