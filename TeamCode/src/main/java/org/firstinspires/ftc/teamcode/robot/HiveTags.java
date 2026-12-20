package org.firstinspires.ftc.teamcode.robot;

/**
 * Which hive and which CELL each AprilTag is on (Competition Manual TU13, section 9, figure 9-17):
 *
 * <pre>
 *   30-33  RED  hive, CELL on the side opposite the audience  (PARK side for red)
 *   34-37  RED  hive, CELL on the audience side               (GARDEN side for red)
 *   38-41  BLUE hive, CELL on the audience side               (PARK side for blue)
 *   42-45  BLUE hive, CELL on the side opposite the audience  (GARDEN side for blue)
 * </pre>
 *
 * The park/garden meaning matches the field's 180 degree symmetry: red's far CELL turns into
 * blue's audience CELL. Every other ID is not a hive tag.
 */
public final class HiveTags {
    public enum Side { AUDIENCE, FAR }

    private HiveTags() {
    }

    /** True for the 16 hive tags, 30 to 45. */
    public static boolean isHiveTag(int id) {
        return id >= 30 && id <= 45;
    }

    /** The alliance whose hive the tag is on, or null when it is not a hive tag. */
    public static RobotConfig.AllianceColor allianceOf(int id) {
        if (id >= 30 && id <= 37) {
            return RobotConfig.AllianceColor.RED;
        }
        if (id >= 38 && id <= 45) {
            return RobotConfig.AllianceColor.BLUE;
        }
        return null;
    }

    /** Which CELL of its hive the tag is on, or null when it is not a hive tag. */
    public static Side sideOf(int id) {
        if ((id >= 30 && id <= 33) || (id >= 42 && id <= 45)) {
            return Side.FAR;
        }
        if (id >= 34 && id <= 41) {
            return Side.AUDIENCE;
        }
        return null;
    }

    /** True when the tag is on this alliance's own hive. */
    public static boolean isOurs(int id, RobotConfig.AllianceColor alliance) {
        return alliance != null && alliance == allianceOf(id);
    }

    /** PARK or GARDEN for one of this alliance's own tags, or null for any other tag. */
    public static RobotConfig.TipState tipSideOf(int id, RobotConfig.AllianceColor alliance) {
        if (!isOurs(id, alliance)) {
            return null;
        }
        boolean far = sideOf(id) == Side.FAR;
        if (alliance == RobotConfig.AllianceColor.RED) {
            return far ? RobotConfig.TipState.PARK : RobotConfig.TipState.GARDEN;
        }
        return far ? RobotConfig.TipState.GARDEN : RobotConfig.TipState.PARK;
    }

    /** For telemetry, e.g. "RED hive, audience CELL". */
    public static String describe(int id) {
        RobotConfig.AllianceColor alliance = allianceOf(id);
        if (alliance == null) {
            return "not a hive tag";
        }
        return alliance + " hive, " + (sideOf(id) == Side.FAR ? "far" : "audience") + " CELL";
    }
}
