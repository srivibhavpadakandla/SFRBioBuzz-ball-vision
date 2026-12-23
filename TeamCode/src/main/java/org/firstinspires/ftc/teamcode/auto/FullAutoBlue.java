package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Full Auto Blue", group = "Auto")
public class FullAutoBlue extends AutoBase {
    public FullAutoBlue() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(87.744, 132.218, 270);
    }

    @Override
    protected Command autoRoutine() {
        return Baseline.routine(this);
    }
}
