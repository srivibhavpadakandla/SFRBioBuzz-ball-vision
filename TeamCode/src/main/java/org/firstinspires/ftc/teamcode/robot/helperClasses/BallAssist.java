package org.firstinspires.ftc.teamcode.robot.helperClasses;

import java.util.List;

/** Helps the driver point the intake at a ball. The driver still controls the speed. */
public final class BallAssist {
    private BallAssist() { }

    /** Degrees from straight ahead to the ball, positive to the left. */
    public static double bearing(BallMap.Ball ball, double robotX, double robotY, double headingDegrees) {
        double direction = Math.toDegrees(Math.atan2(ball.y - robotY, ball.x - robotX));
        return Math.IEEEremainder(direction - headingDegrees, 360);
    }

    /**
     * Keeps the current ball while it's still in front, so the robot doesn't swing between two.
     * @param currentId id of the ball being lined up with, or -1
     * @return the ball to line up with, or null if none is in front of the robot
     */
    public static BallMap.Ball choose(List<BallMap.Ball> balls, double robotX, double robotY,
                                      double headingDegrees, int currentId, double widestBearing) {
        BallMap.Ball nearest = null;
        double nearestDistance = Double.MAX_VALUE;
        for (BallMap.Ball ball : balls) {
            if (Math.abs(bearing(ball, robotX, robotY, headingDegrees)) > widestBearing) {
                continue;
            }
            if (ball.id == currentId) {
                return ball;
            }
            double distance = Math.hypot(ball.x - robotX, ball.y - robotY);
            if (distance < nearestDistance) {
                nearest = ball;
                nearestDistance = distance;
            }
        }
        return nearest;
    }

    /** Where the robot's centre has to stop to have its intake on the ball: {x, y, heading in degrees}. */
    public static double[] intakeSpot(BallMap.Ball ball, double robotX, double robotY, double intakeReach) {
        double direction = Math.atan2(ball.y - robotY, ball.x - robotX);
        return new double[] {
                ball.x - intakeReach * Math.cos(direction),
                ball.y - intakeReach * Math.sin(direction),
                Math.toDegrees(direction)
        };
    }

    /** Degrees round the ball from the straight approach, nearest first. */
    private static final double[] OTHER_SIDES = {45, -45, 90, -90, 135, -135, 180};

    /** Says whether the robot may stop at a spot: {x, y, heading in degrees}. */
    public interface SpotCheck {
        boolean canStopAt(double[] spot);
    }

    /**
     * For a ball the robot can't drive straight at, such as one beside a wall.
     * @return the first spot round the ball that the check allows, like intakeSpot(), or null if none
     */
    public static double[] otherIntakeSpot(BallMap.Ball ball, double robotX, double robotY, double intakeReach,
                                           SpotCheck check) {
        double straight = Math.atan2(ball.y - robotY, ball.x - robotX);
        for (double turned : OTHER_SIDES) {
            double direction = straight + Math.toRadians(turned);
            double[] spot = {
                    ball.x - intakeReach * Math.cos(direction),
                    ball.y - intakeReach * Math.sin(direction),
                    Math.IEEEremainder(Math.toDegrees(direction), 360)
            };
            if (check.canStopAt(spot)) {
                return spot;
            }
        }
        return null;
    }

    /** Turn power for Drivetrain.drive(), where positive turns right. */
    public static double turnPower(double bearingDegrees, double powerPerDegree, double most) {
        return Math.max(-most, Math.min(most, -bearingDegrees * powerPerDegree));
    }
}
