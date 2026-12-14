package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Vision Auto Red (untested)", group = "Auto")
public class VisionAutoRed extends VisionAutoBase {
    public VisionAutoRed() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(58.6072, 10.1332, 90);
    }
}
