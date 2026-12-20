package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.auto.FullAutoRed;
import org.firstinspires.ftc.teamcode.teleop.CompTeleopRed;
import org.junit.Test;

/**
 * If init() fails (a device missing from the config, say) the SDK still calls stop(). stop() must not
 * fail as well, or its error replaces the useful one on the Driver Station.
 */
public class StopAfterFailedInitTest {
    @Test
    public void theTeleopStopsCleanlyWhenNothingWasBuilt() {
        new CompTeleopRed().stop();
    }

    @Test
    public void anAutoStopsCleanlyWhenNothingWasBuilt() {
        new FullAutoRed().stop();
    }
}
