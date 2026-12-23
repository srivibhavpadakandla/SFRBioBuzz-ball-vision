package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Full Auto Red", group = "Auto")
public class FullAutoRed extends AutoBase {
    public FullAutoRed() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(54.873, 6.108, 90);
    }

    @Override
    protected Command autoRoutine() {
        return Baseline.routine(this);
    }
}
