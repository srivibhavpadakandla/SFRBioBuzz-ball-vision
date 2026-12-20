package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The tag table against the manual (TU13 figure 9-17) and the team's park/garden sides. */
public class HiveTagsTest {
    private static final RobotConfig.AllianceColor RED = RobotConfig.AllianceColor.RED;
    private static final RobotConfig.AllianceColor BLUE = RobotConfig.AllianceColor.BLUE;

    @Test
    public void tagsMatchTheManual() {
        for (int id = 30; id <= 33; id++) {
            assertEquals(RED, HiveTags.allianceOf(id));
            assertEquals(HiveTags.Side.FAR, HiveTags.sideOf(id));
        }
        for (int id = 34; id <= 37; id++) {
            assertEquals(RED, HiveTags.allianceOf(id));
            assertEquals(HiveTags.Side.AUDIENCE, HiveTags.sideOf(id));
        }
        for (int id = 38; id <= 41; id++) {
            assertEquals(BLUE, HiveTags.allianceOf(id));
            assertEquals(HiveTags.Side.AUDIENCE, HiveTags.sideOf(id));
        }
        for (int id = 42; id <= 45; id++) {
            assertEquals(BLUE, HiveTags.allianceOf(id));
            assertEquals(HiveTags.Side.FAR, HiveTags.sideOf(id));
        }
    }

    @Test
    public void otherTagsAreNotHiveTags() {
        for (int id : new int[] {0, 20, 29, 46, 586}) {
            assertFalse(HiveTags.isHiveTag(id));
            assertNull(HiveTags.allianceOf(id));
            assertNull(HiveTags.tipSideOf(id, RED));
        }
    }

    @Test
    public void theOtherAlliancesHiveIsIgnored() {
        assertTrue(HiveTags.isOurs(31, RED));
        assertFalse(HiveTags.isOurs(31, BLUE));
        assertNull(HiveTags.tipSideOf(40, RED));
        assertNull(HiveTags.tipSideOf(35, BLUE));
    }

    @Test
    public void parkAndGardenSidesAreTheOnesTheTeamUsed() {
        assertEquals(RobotConfig.TipState.PARK, HiveTags.tipSideOf(30, RED));
        assertEquals(RobotConfig.TipState.GARDEN, HiveTags.tipSideOf(36, RED));
        assertEquals(RobotConfig.TipState.PARK, HiveTags.tipSideOf(39, BLUE));
        assertEquals(RobotConfig.TipState.GARDEN, HiveTags.tipSideOf(44, BLUE));
    }

    @Test
    public void describesWhereATagIs() {
        assertEquals("BLUE hive, audience CELL", HiveTags.describe(38));
        assertEquals("RED hive, far CELL", HiveTags.describe(33));
    }
}
