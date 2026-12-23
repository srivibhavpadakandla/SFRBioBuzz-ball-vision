package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;

/** Apart from Tuning, because TeamCode/build.gradle leaves this one out while AutoOffsets.java is missing. */
public class PinpointTuning {
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }
}
