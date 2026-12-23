package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class PoseHistoryTest {
    private final PoseHistory history = new PoseHistory();

    @Test
    public void knowsWhereTheRobotWasBetweenTwoMoments() {
        history.record(1.0, new Pose(10, 20, 0));
        history.record(1.1, new Pose(12, 30, Math.toRadians(40)));

        assertPose(11, 25, 20, history.at(1.05));
    }

    @Test
    public void turnsTheShortWayPastTheJumpFrom360To0() {
        history.record(1.0, new Pose(0, 0, Math.toRadians(350)));
        history.record(1.1, new Pose(0, 0, Math.toRadians(10)));
        assertPose(0, 0, 0, history.at(1.05));

        history.record(1.2, new Pose(0, 0, Math.toRadians(340)));
        assertPose(0, 0, 355, history.at(1.15));
    }

    @Test
    public void goesBackFurtherThanTheSlowestPictureHoweverFastTheLoop() {
        for (int millisecond = 0; millisecond < 3000; millisecond += 2) {
            history.record(millisecond / 1000.0, new Pose(millisecond, 0, 0));
        }

        assertEquals(2000, history.at(2.0).x(), 1e-6);
    }

    private static void assertPose(double x, double y, double headingDegrees, Pose pose) {
        assertEquals(x, pose.x(), 1e-6);
        assertEquals(y, pose.y(), 1e-6);
        assertEquals("heading", 0, Math.IEEEremainder(Math.toDegrees(pose.heading()) - headingDegrees, 360), 1e-6);
    }
}
