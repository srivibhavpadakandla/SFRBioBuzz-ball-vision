package org.firstinspires.ftc.teamcode.robot.helperClasses;

/**
 * Works out where a ball on the floor is from where it appears in the picture.
 * Follows the line of sight down until it reaches the height of the ball's centre.
 * Distances in inches, angles in degrees, counter-clockwise positive.
 * In the picture, "right" and "up" are measured from the lens centre, in focal lengths.
 */
public final class BallLocator {
    private final double cameraHeight;
    private final double pitch; // radians from here on
    private final double yaw;
    private final double cameraForward;
    private final double cameraLeft;

    public BallLocator(double cameraHeight, double cameraPitchUp, double cameraForward, double cameraLeft,
                       double cameraYawLeft) {
        this.cameraHeight = cameraHeight;
        this.pitch = Math.toRadians(cameraPitchUp);
        this.yaw = Math.toRadians(cameraYawLeft);
        this.cameraForward = cameraForward;
        this.cameraLeft = cameraLeft;
    }

    /** @return {forward, left} from the robot's centre, or null if the line never reaches the floor */
    public double[] toRobot(double right, double up, double ballRadius) {
        double depth = floorDepth(right, up, ballRadius);
        if (Double.isNaN(depth)) {
            return null;
        }
        double ahead = depth * (Math.cos(pitch) - Math.sin(pitch) * up);
        double left = -depth * right;
        return new double[] {
                cameraForward + ahead * Math.cos(yaw) - left * Math.sin(yaw),
                cameraLeft + ahead * Math.sin(yaw) + left * Math.cos(yaw)
        };
    }

    /** How far along the lens's own axis a ball on the floor is, or NaN if the line never reaches the floor. */
    public double floorDepth(double right, double up, double ballRadius) {
        double rayForward = Math.cos(pitch) - Math.sin(pitch) * up;
        double rayUp = Math.sin(pitch) + Math.cos(pitch) * up;
        double drop = cameraHeight - ballRadius;
        // Written so that NaN (camera not measured) also ends up here
        if (!(rayUp < 0 && rayForward > 0 && drop > 0) || Double.isNaN(right + yaw)) {
            return Double.NaN;
        }
        return drop / -rayUp;
    }

    /** The same distance, worked out from how big the ball looks instead. Good for catching mistakes. */
    public static double sizeDepth(double sizeInPicture, double ballRadius) {
        return 2 * ballRadius / sizeInPicture;
    }

    /** The opposite of toRobot: where a ball would show up, as {right, up}, or null if behind the lens. */
    public double[] toView(double[] fromRobot, double ballRadius) {
        double forward = fromRobot[0] - cameraForward;
        double left = fromRobot[1] - cameraLeft;
        double ahead = forward * Math.cos(yaw) + left * Math.sin(yaw);
        double aside = -forward * Math.sin(yaw) + left * Math.cos(yaw);
        double up = ballRadius - cameraHeight;
        double depth = ahead * Math.cos(pitch) + up * Math.sin(pitch);
        if (!(depth > 0)) {
            return null;
        }
        return new double[] {-aside / depth, (-ahead * Math.sin(pitch) + up * Math.cos(pitch)) / depth};
    }

    /**
     * Works out how the camera is tilted and turned from one ball at a measured spot.
     * @param right, up     where that ball shows up in the picture
     * @param ballForward   where the ball really is, from the robot's centre
     * @return {pitch up, yaw left} in degrees, or null if the measurements can't be right
     */
    public static double[] solveAim(double right, double up, double cameraHeight, double cameraForward,
                                    double cameraLeft, double ballForward, double ballLeft, double ballRadius) {
        double forward = ballForward - cameraForward;
        double left = ballLeft - cameraLeft;
        double drop = cameraHeight - ballRadius;
        double below = Math.atan2(drop, Math.hypot(forward, left)); // how far below level the ball really is
        double sine = Math.sin(below) * Math.sqrt(1 + right * right + up * up) / Math.sqrt(1 + up * up);
        if (!(drop > 0 && forward > 0 && sine <= 1)) {
            return null;
        }
        double pitch = -Math.asin(sine) - Math.atan(up);
        double rayForward = Math.cos(pitch) - Math.sin(pitch) * up;
        double yaw = Math.atan2(left, forward) - Math.atan2(-right, rayForward);
        return new double[] {Math.toDegrees(pitch), Math.toDegrees(yaw)};
    }

    /** Turns {forward, left} from the robot's centre into field {x, y}. */
    public static double[] toField(double[] fromRobot, double robotX, double robotY, double headingDegrees) {
        double angle = Math.toRadians(headingDegrees);
        return new double[] {
                robotX + fromRobot[0] * Math.cos(angle) - fromRobot[1] * Math.sin(angle),
                robotY + fromRobot[0] * Math.sin(angle) + fromRobot[1] * Math.cos(angle)
        };
    }

    /** The opposite of toField: field {x, y} into {forward, left} from the robot's centre. */
    public static double[] fromField(double x, double y, double robotX, double robotY, double headingDegrees) {
        double angle = Math.toRadians(headingDegrees);
        double dx = x - robotX;
        double dy = y - robotY;
        return new double[] {
                dx * Math.cos(angle) + dy * Math.sin(angle),
                -dx * Math.sin(angle) + dy * Math.cos(angle)
        };
    }
}
