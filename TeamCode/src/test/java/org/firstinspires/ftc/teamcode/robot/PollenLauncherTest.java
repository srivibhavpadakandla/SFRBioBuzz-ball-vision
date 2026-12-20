package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.junit.Test;

public class PollenLauncherTest {
    private static final double TARGET_TICKS_PER_SECOND = 1400;

    private final DcMotorEx flywheel = mock(DcMotorEx.class);
    private final VoltageSensor battery = mock(VoltageSensor.class);

    private PollenLauncher launcherWithFlywheelAt(double ticksPerSecond) {
        ShooterConfig.pollenElementVelocity = new double[] {0, TARGET_TICKS_PER_SECOND, 0};
        when(battery.getVoltage()).thenReturn(12.5);
        when(flywheel.getVelocity()).thenReturn(ticksPerSecond);
        return new PollenLauncher(flywheel, battery);
    }

    @Test
    public void aFlywheelAtItsTargetSpeedIsReady() {
        PollenLauncher launcher = launcherWithFlywheelAt(TARGET_TICKS_PER_SECOND);

        launcher.setLauncher();

        assertTrue(launcher.goodShooterConfig());
    }

    @Test
    public void aFlywheelFarFromItsTargetSpeedIsNotReady() {
        PollenLauncher launcher = launcherWithFlywheelAt(TARGET_TICKS_PER_SECOND / 2);

        launcher.setLauncher();

        assertFalse(launcher.goodShooterConfig());
    }

    @Test
    public void aStoppedFlywheelIsNotReadyEvenThoughItIsAtItsTargetOfZero() {
        PollenLauncher launcher = launcherWithFlywheelAt(0);
        launcher.setLauncher();

        launcher.stopShooter();
        launcher.setLauncher();

        assertFalse(launcher.goodShooterConfig());
    }
}
