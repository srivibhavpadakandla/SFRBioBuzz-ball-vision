package org.firstinspires.ftc.teamcode.tests;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

public class BallsLeftAloneTest {
    private static final double[] BEHIND_THE_LEG = {51.5, 62};
    private static final double[] THREE_INCHES_FROM_THERE = {52, 65};
    private static final double[] OUTSIDE_THE_FIELD = {72, 150};
    private static final double[] IN_THE_OPEN = {20, 100};
    private final BallsLeftAlone balls = new BallsLeftAlone();
    private final Pose here = PoseFactory.degrees().of(52, 36, 90);

    @Test
    public void knowsABallAgainWhenItSeesItALittleElsewhere() {
        balls.giveUpOn(BEHIND_THE_LEG);

        assertTrue(balls.has(new double[] {54, 60}));
        assertFalse(balls.has(new double[] {60, 60}));
        assertEquals(1, balls.count());
    }

    @Test
    public void triesThemAgainFromAnotherPlace() {
        balls.giveUpOn(BEHIND_THE_LEG);

        balls.robotMoved();

        assertFalse(balls.has(BEHIND_THE_LEG));
    }

    @Test
    public void goesRoundToEachBallOnlyOnceUntilItHasGotOne() {
        assertNotNull("skips the one it can't get to from anywhere", placeToTake(OUTSIDE_THE_FIELD, BEHIND_THE_LEG));

        balls.robotMoved();
        assertNull("it didn't work from there either", placeToTake(OUTSIDE_THE_FIELD, BEHIND_THE_LEG));

        balls.forget();
        assertNotNull(placeToTake(OUTSIDE_THE_FIELD, BEHIND_THE_LEG));
    }

    @Test
    public void goesRoundAgainOnceItKnowsBetterWhereTheBallIs() {
        assertNotNull(placeToTake(BEHIND_THE_LEG));

        assertNull("that is no news", placeToTake(new double[] {52, 63}));
        assertNotNull("but this is", placeToTake(THREE_INCHES_FROM_THERE));
    }

    @Test
    public void givesUpOnABallThatIsStillThereAfterItDroveOverIt() {
        balls.droveOver(IN_THE_OPEN, true);
        assertFalse("what it sees there now may be another", balls.has(IN_THE_OPEN));

        balls.droveOver(IN_THE_OPEN, true);

        assertTrue(balls.has(IN_THE_OPEN));
        assertNull("nor does it go round to it", placeToTake(IN_THE_OPEN));
    }

    @Test
    public void leavesABallItDroveOverTwiceAloneWhereverItGoes() {
        balls.droveOver(IN_THE_OPEN, true);
        balls.droveOver(IN_THE_OPEN, true);

        assertEquals("one ball", 1, balls.count());
        balls.robotMoved();
        balls.droveOver(BEHIND_THE_LEG, true);

        assertTrue("it may be no ball at all", balls.has(IN_THE_OPEN));
        assertNull("nor does it go round to it", placeToTake(IN_THE_OPEN));
        assertEquals(1, balls.count());

        balls.forget();
        assertFalse(balls.has(IN_THE_OPEN));
    }

    @Test
    public void triesThatPlaceAgainLaterIfItCannotTellWhetherABallWentIn() {
        balls.droveOver(IN_THE_OPEN, false);
        balls.droveOver(IN_THE_OPEN, false);
        assertTrue("not right away", balls.has(IN_THE_OPEN));

        balls.robotMoved();

        assertFalse("each of them may have been another ball", balls.has(IN_THE_OPEN));
    }

    @Test
    public void takesAsManyAsThereAreWhileTheyKeepGoingIn() {
        for (int i = 0; i < 4; i++) {
            balls.droveOver(IN_THE_OPEN, true);
            balls.forget(); // it went in
        }

        assertFalse(balls.has(IN_THE_OPEN));
    }

    @Test
    public void goesRoundAgainOnceItHasDrivenOverAnother() {
        balls.giveUpOn(BEHIND_THE_LEG);

        balls.droveOver(IN_THE_OPEN, true);

        assertNotNull(placeToTake(BEHIND_THE_LEG));
    }

    @Test
    public void doesNotGoRoundToABallBehindSomethingThatIsNotOnTheMap() {
        balls.giveUpOn(BEHIND_THE_LEG);

        assertTrue(balls.has(BEHIND_THE_LEG));
        assertNull("whatever it bumped into may be on the way there too", placeToTake(BEHIND_THE_LEG));
        assertNull("wherever it seems to be next", placeToTake(THREE_INCHES_FROM_THERE));
    }

    private Pose placeToTake(double[]... ofThese) {
        return balls.placeToTakeOneFrom(here, Arrays.asList(ofThese), Collections.emptyList());
    }
}
