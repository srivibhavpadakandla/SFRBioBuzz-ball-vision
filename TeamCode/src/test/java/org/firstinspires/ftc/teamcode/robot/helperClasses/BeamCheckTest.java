package org.firstinspires.ftc.teamcode.robot.helperClasses;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BeamCheckTest {
    @Test
    public void isNotCheckedUntilItHasBeenSeenBothWays() {
        BeamCheck beam = new BeamCheck();
        beam.update(false);
        assertFalse(beam.isChecked());
        assertTrue(beam.text().contains("pass a ball through"));

        beam.update(true);

        assertTrue(beam.isChecked());
    }

    @Test
    public void aBeamThatIsAlwaysBlockedSaysSo() {
        BeamCheck beam = new BeamCheck();

        beam.update(true);

        assertFalse(beam.isChecked());
        assertTrue(beam.text().contains("blocked the whole time"));
    }
}
