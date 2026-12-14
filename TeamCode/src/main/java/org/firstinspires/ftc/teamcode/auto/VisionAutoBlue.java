package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Vision Auto Blue (untested)", group = "Auto")
public class VisionAutoBlue extends VisionAutoBase {
    public VisionAutoBlue() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(82.1118, 132.5591, 270);
    }
}
