package org.firstinspires.ftc.teamcode.robot.avoidance;

/**
 * One robot seen by the camera, relative to the camera: bearing (radians, left positive) and
 * range (inches, along the floor).
 */
public final class RobotSighting {
    public final double bearingRad;
    public final double rangeIn;

    public RobotSighting(double bearingRad, double rangeIn) {
        this.bearingRad = bearingRad;
        this.rangeIn = rangeIn;
    }

    /**
     * Where this sighting is on the field, given the robot's pose (heading in radians) and where
     * the camera sits on the robot.
     *
     * @return {x, y} in field inches
     */
    public double[] toField(double robotX, double robotY, double robotHeadingRad,
                            double cameraForwardIn, double cameraLeftIn, double cameraYawRad) {
        double cos = Math.cos(robotHeadingRad);
        double sin = Math.sin(robotHeadingRad);
        double cameraX = robotX + cameraForwardIn * cos - cameraLeftIn * sin;
        double cameraY = robotY + cameraForwardIn * sin + cameraLeftIn * cos;
        double angle = robotHeadingRad + cameraYawRad + bearingRad;
        return new double[] {cameraX + rangeIn * Math.cos(angle), cameraY + rangeIn * Math.sin(angle)};
    }
}
