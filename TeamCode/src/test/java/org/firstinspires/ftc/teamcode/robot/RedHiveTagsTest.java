package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

public class RedHiveTagsTest {
    private static final double PITCH = 62.6;

    private static LLResultTypes.FiducialResult tag(int id, double tx, double ty, double area) {
        LLResultTypes.FiducialResult t = mock(LLResultTypes.FiducialResult.class);
        when(t.getFiducialId()).thenReturn(id);
        when(t.getTargetXDegrees()).thenReturn(tx);
        when(t.getTargetYDegrees()).thenReturn(ty);
        when(t.getTargetArea()).thenReturn(area);
        return t;
    }

    @Test
    public void onlyTags30To37AreTheRedHive() {
        for (int id = 30; id <= 37; id++) {
            assertTrue(RedHiveTags.isRedHiveTag(id));
        }
        assertFalse(RedHiveTags.isRedHiveTag(29));
        for (int id = 38; id <= 45; id++) {
            assertFalse(RedHiveTags.isRedHiveTag(id)); // blue hive
        }
    }

    @Test
    public void flatCameraTurnIsJustTx() {
        assertEquals(10, RedHiveTags.turnDegrees(10, 0, 0), 1e-9);
        assertEquals(-25, RedHiveTags.turnDegrees(-25, 7, 0), 1e-9);
    }

    @Test
    public void centeredTagNeedsNoTurnAtAnyTilt() {
        assertEquals(0, RedHiveTags.turnDegrees(0, 15, PITCH), 1e-9);
        assertEquals(0, RedHiveTags.turnDegrees(0, -15, PITCH), 1e-9);
    }

    @Test
    public void tiltedCameraTurnsMoreThanTx() {
        // tx 10 at the middle of the picture on a 62.6 deg tilt: atan(tan10 / cos62.6) = 21.0 deg
        double expected = Math.toDegrees(Math.atan(Math.tan(Math.toRadians(10)) / Math.cos(Math.toRadians(PITCH))));
        assertEquals(expected, RedHiveTags.turnDegrees(10, 0, PITCH), 1e-9);
        assertEquals(21.0, RedHiveTags.turnDegrees(10, 0, PITCH), 0.1);
        // higher in the picture is closer to straight up, so the same tx means even more turn
        assertTrue(RedHiveTags.turnDegrees(10, 15, PITCH) > RedHiveTags.turnDegrees(10, 0, PITCH));
        assertTrue(RedHiveTags.turnDegrees(10, -15, PITCH) < RedHiveTags.turnDegrees(10, 0, PITCH));
        assertEquals(-RedHiveTags.turnDegrees(10, 15, PITCH), RedHiveTags.turnDegrees(-10, 15, PITCH), 1e-9);
    }

    @Test
    public void turnMatchesAPointWorkedOutIn3D() {
        // A point 1 m ahead, 0.3 m right, 2 m up of a camera pitched 62.6 deg up
        double p = Math.toRadians(PITCH);
        double ahead = 1, right = 0.3, up = 2;
        double camForward = ahead * Math.cos(p) + up * Math.sin(p);
        double camUp = -ahead * Math.sin(p) + up * Math.cos(p);
        double tx = Math.toDegrees(Math.atan(right / camForward));
        double ty = Math.toDegrees(Math.atan(camUp / camForward));
        assertEquals(Math.toDegrees(Math.atan2(right, ahead)), RedHiveTags.turnDegrees(tx, ty, PITCH), 1e-9);
    }

    @Test
    public void blueAndOtherTagsAreIgnored() {
        assertTrue(Double.isNaN(RedHiveTags.redHiveTurnDegrees(
                Arrays.asList(tag(40, 5, 0, 1), tag(12, -5, 0, 1)), PITCH, false)));
        assertTrue(Double.isNaN(RedHiveTags.redHiveTurnDegrees(Collections.emptyList(), PITCH, false)));
        assertTrue(Double.isNaN(RedHiveTags.redHiveTurnDegrees(null, PITCH, false)));
        double onlyRed = RedHiveTags.redHiveTurnDegrees(Arrays.asList(tag(40, 20, 0, 5), tag(33, 4, 0, 1)), PITCH, false);
        assertEquals(RedHiveTags.turnDegrees(4, 0, PITCH), onlyRed, 1e-9);
        assertEquals("33", RedHiveTags.redTagIds(Arrays.asList(tag(40, 20, 0, 5), tag(33, 4, 0, 1))));
    }

    @Test
    public void severalRedTagsAreAveragedByArea() {
        double a = RedHiveTags.turnDegrees(-6, 0, PITCH);
        double b = RedHiveTags.turnDegrees(6, 0, PITCH);
        double avg = RedHiveTags.redHiveTurnDegrees(Arrays.asList(tag(31, -6, 0, 1), tag(35, 6, 0, 3)), PITCH, false);
        assertEquals((a + 3 * b) / 4, avg, 1e-9);
        assertEquals("31 35", RedHiveTags.redTagIds(Arrays.asList(tag(31, -6, 0, 1), tag(35, 6, 0, 3))));
    }

    @Test
    public void flippedImageReversesTheTurn() {
        double normal = RedHiveTags.redHiveTurnDegrees(Collections.singletonList(tag(30, 8, 10, 1)), PITCH, false);
        double flipped = RedHiveTags.redHiveTurnDegrees(Collections.singletonList(tag(30, -8, -10, 1)), PITCH, true);
        assertEquals(normal, flipped, 1e-9);
    }
}
