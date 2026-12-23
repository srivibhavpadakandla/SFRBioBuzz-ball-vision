package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.robot.RobotConfig.AllianceColor;
import org.firstinspires.ftc.teamcode.robot.RobotConfig.TipState;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** Which side of our hive is up, from the height of its tags, or from there being none to see. */
public class HiveTipTest {
    private static final PoseFactory P = PoseFactory.degrees();
    private static final Pose AUDIENCE_SPOT = P.of(57.56, 30.09, 90); // the Limelight is at y 27.9
    private static final double FROM_THE_SPOT = 29.8; // inches from there to the raised tags, along the floor
    private static final double RAISED = 34.7; // inches above the Limelight
    private static final Pose UNDER_THE_HIVE = P.of(59, 70, 90); // and here at y 67.8 or so, facing the far side
    private static final int RED_FAR_TAG = 31;
    private static final int RED_AUDIENCE_TAG = 35;
    private static final int BLUE_AUDIENCE_TAG = 39;
    private static final int BLUE_FAR_TAG = 43;

    private final HiveTip red = new HiveTip(AllianceColor.RED);
    private double seconds = 0;

    /** A tag straight ahead of the turret that is this far above the Limelight and this far off, on the floor. */
    private static LLResultTypes.FiducialResult tag(int id, double above, double away, double area) {
        LLResultTypes.FiducialResult tag = mock(LLResultTypes.FiducialResult.class);
        when(tag.getFiducialId()).thenReturn(id);
        when(tag.getTargetXDegrees()).thenReturn(0.0);
        when(tag.getTargetYDegrees()).thenReturn(Math.toDegrees(Math.atan2(above, away)) - Turret.llCameraPitchDegrees);
        when(tag.getTargetArea()).thenReturn(area);
        return tag;
    }

    private void read(HiveTip tip, int pictures, Pose there, LLResultTypes.FiducialResult... tags) {
        List<LLResultTypes.FiducialResult> seen = Arrays.asList(tags);
        for (int i = 0; i < pictures; i++) {
            seconds += 0.03;
            tip.read(seen, there, seconds);
        }
    }

    @Test
    public void theSideWhoseTagsAreHighIsUp() {
        read(red, 3, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));

        assertEquals(TipState.GARDEN, red.get());
        assertEquals("inches above the floor", 50, red.getTagHeight(), 2);
    }

    @Test
    public void underTheHiveTheLoweredTagsLookBiggerButAreLower() {
        read(red, 3, UNDER_THE_HIVE, tag(RED_FAR_TAG, 19, 15.5, 3), tag(RED_AUDIENCE_TAG, 34, 16, 1));

        assertEquals("the far side is the lowered one", TipState.GARDEN, red.get());
    }

    @Test
    public void needsThreePicturesInARowThatSayTheSame() {
        read(red, 2, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));
        assertNull(red.get());

        read(red, 1, UNDER_THE_HIVE, tag(RED_FAR_TAG, 34, 16, 1));
        read(red, 2, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));
        assertNull("they were not in a row", red.get());

        read(red, 1, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));
        assertEquals(TipState.GARDEN, red.get());
    }

    @Test
    public void aTagHalfwayUpTellsNothing() {
        read(red, 5, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, 27, FROM_THE_SPOT, 1)); // the hive is just tipping

        assertNull(red.get());
    }

    @Test
    public void looksAtOurHiveOnly() {
        read(red, 5, AUDIENCE_SPOT, tag(BLUE_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));
        red.read(null, AUDIENCE_SPOT, seconds);

        assertNull(red.get());
    }

    @Test
    public void aSideIsSeenUpUntilAMomentAfterTheLastPictureOfIt() {
        read(red, 1, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));

        assertTrue(red.isSeenUp(TipState.GARDEN, seconds + 0.1));
        assertTrue("that's the same side", red.isSeenUp(TipState.GARDEN_IDK, seconds + 0.1));
        assertFalse("that isn't", red.isSeenUp(TipState.PARK, seconds + 0.1));
        assertFalse("too long ago", red.isSeenUp(TipState.GARDEN, seconds + HiveTip.SEEN_SECONDS + 0.1));
    }

    @Test
    public void isNotSeenUpAnyMoreOnceItIsHalfwayDown() {
        read(red, 3, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));
        read(red, 1, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, 25, 28.5, 1));

        assertFalse(red.isSeenUp(TipState.GARDEN, seconds));
    }

    @Test
    public void tagsThatReadALittleLowAreStillThere() {
        for (int i = 0; i < 30; i++) { // a second, with the Limelight tilted a few degrees more than it should be
            read(red, 1, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED - 7, FROM_THE_SPOT, 1));
            red.look(TipState.GARDEN, true, seconds);
        }

        assertTrue(red.isSeenUp(TipState.GARDEN, seconds));
        assertNull("so it doesn't go over to the other side", red.get());
    }

    @Test
    public void onBlueTheGardenSideIsTheFarOne() {
        assertTrue(HiveTip.isFarSide(TipState.PARK, AllianceColor.RED));
        assertFalse(HiveTip.isFarSide(TipState.GARDEN_IDK, AllianceColor.RED));
        assertTrue(HiveTip.isFarSide(TipState.GARDEN, AllianceColor.BLUE));
        assertFalse(HiveTip.isFarSide(TipState.PARK_IDK, AllianceColor.BLUE));

        HiveTip blue = new HiveTip(AllianceColor.BLUE);
        read(blue, 3, P.of(83.94, 111.41, 270), tag(BLUE_FAR_TAG, RAISED, FROM_THE_SPOT, 1));
        assertEquals(TipState.GARDEN, blue.get());
    }

    @Test
    public void noTagsFromAShootingSpotMeansTheOtherSideIsUp() {
        look(red, TipState.GARDEN, 0, 0.4);
        assertNull("too soon to say", red.get());

        look(red, TipState.GARDEN, 0.4, 0.7);
        assertEquals(TipState.PARK_IDK, red.get());
    }

    @Test
    public void onlyCountsTheTimeThatItLooksInOneGo() {
        look(red, TipState.GARDEN, 0, 0.4);
        red.look(TipState.GARDEN, false, 0.41); // the turret was not on the hive for a moment

        look(red, TipState.GARDEN, 0.42, 0.8);

        assertNull(red.get());
    }

    @Test
    public void oneTagIsEnoughToKnowThatThereAreSome() {
        look(red, TipState.GARDEN, 0, 0.4);
        read(red, 1, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));

        look(red, TipState.GARDEN, 0.4, 0.8);

        assertNull("neither seen often enough nor missing for long enough", red.get());
    }

    @Test
    public void takesTheLimelightToBeBlindOnceItHasSeenNothingFromBothSidesAndBack() {
        look(red, TipState.GARDEN, 0, 0.6);
        red.look(TipState.PARK, false, 3); // on the way
        look(red, TipState.PARK, 5, 5.6);
        red.look(TipState.GARDEN, false, 8);
        assertFalse("the first time it may have been in someone's way", red.isBlind());
        assertEquals(TipState.GARDEN_IDK, red.get());

        look(red, TipState.GARDEN, 10, 12);

        assertTrue(red.isBlind());
        assertEquals("and it stays on this side", TipState.GARDEN_IDK, red.get());
    }

    @Test
    public void isNotBlindAnyMoreOnceItSeesATag() {
        look(red, TipState.GARDEN, 0, 0.6);
        red.look(TipState.PARK, false, 3); // on the way
        look(red, TipState.PARK, 5, 5.6);
        red.look(TipState.GARDEN, false, 8);
        look(red, TipState.GARDEN, 10, 12);

        read(red, 3, AUDIENCE_SPOT, tag(RED_AUDIENCE_TAG, RAISED, FROM_THE_SPOT, 1));

        assertFalse(red.isBlind());
        assertEquals(TipState.GARDEN, red.get());
    }

    /** Has the hive in view from the shooting spot on that side, every hundredth of a second. */
    private static void look(HiveTip tip, TipState from, double fromSeconds, double untilSeconds) {
        for (double now = fromSeconds; now < untilSeconds; now += 0.01) {
            tip.look(from, true, now);
        }
    }
}
