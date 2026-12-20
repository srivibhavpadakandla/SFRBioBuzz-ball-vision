package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import java.util.List;
import java.util.ArrayList;

public class HiveVision {
    public int id;
    public double tx;
    public boolean isGardenSide = false;
    public RobotConfig.TipState tipState = RobotConfig.TipState.IDK;
    public double ty;
    public double distance;
    private RobotHardware robot;

    public HiveVision(RobotHardware robot) {
        this.robot = robot;
        robot.limelight.pipelineSwitch(0);

    }

    /** Our hive tag seen biggest this frame (closest and most face-on), or -1 when none. */
    public int seenTagId = -1;
    /** Where that tag is, e.g. "RED hive, audience CELL". */
    public String seenTagDescription = "none";

    /**
     * Reads the tags on our own alliance's hive only (see {@link HiveTags}). The other hive's tags,
     * and any other tag, are ignored. tx, ty and distance come from our largest tag in view.
     */
    private void getAllResults(RobotConfig.AllianceColor allianceColor) {
        seenTagId = -1;
        seenTagDescription = "none";
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            if (!HiveTags.isOurs(fiducial.getFiducialId(), allianceColor)) {
                continue;
            }
            if (best == null || fiducial.getTargetArea() > best.getTargetArea()) {
                best = fiducial;
            }
        }
        if (best == null) {
            return;
        }
        id = best.getFiducialId();
        seenTagId = id;
        seenTagDescription = HiveTags.describe(id);
        tx = best.getTargetXDegrees();
        ty = best.getTargetYDegrees();
        Pose3D inTagSpace = best.getRobotPoseTargetSpace();
        if (inTagSpace != null && inTagSpace.getPosition() != null) {
            distance = inTagSpace.getPosition().z;
        }
    }

    /** Average size of our own hive's tags in view, or 0 when none are. */
    public double getAverageTa(RobotConfig.AllianceColor allianceColor) {
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return 0;
        }
        double total = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            if (HiveTags.isOurs(fiducial.getFiducialId(), allianceColor)) {
                total += fiducial.getTargetArea();
                count++;
            }
        }
        return count == 0 ? 0 : total / count;
    }

    /** Horizontal angle (degrees) to our hive tag seen last. The old (tx + ty) / 2 mixed two axes. */
    public double getTargetHeading() {
        return tx;
    }

    public void updateRead (RobotConfig.AllianceColor allianceColor) {
        getAllResults(allianceColor);
        updateHiveTipState(allianceColor);
    }

    /** Which side of our hive is tipped down: the CELL whose tags look bigger is closer to us. */
    private void updateHiveTipState(RobotConfig.AllianceColor allianceColor) {
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            tipState = Drivetrain.getReversedPedroNaiveTipState(allianceColor);
            return;
        }
        double parkSideSizes = 0.0;
        double gardenSideSizes = 0.0;
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            RobotConfig.TipState side = HiveTags.tipSideOf(fiducial.getFiducialId(), allianceColor);
            if (side == RobotConfig.TipState.PARK) {
                parkSideSizes += fiducial.getTargetArea();
            } else if (side == RobotConfig.TipState.GARDEN) {
                gardenSideSizes += fiducial.getTargetArea();
            }
        }
        if (parkSideSizes > gardenSideSizes) {
            tipState = RobotConfig.TipState.PARK;
        } else if (parkSideSizes < gardenSideSizes) {
            tipState = RobotConfig.TipState.GARDEN;
        } else {
            tipState = Drivetrain.getReversedPedroNaiveTipState(allianceColor);
        }
    }

    public RobotConfig.TipState getHiveTipState(RobotConfig.AllianceColor color) {
        updateHiveTipState(color);
        return tipState;
    }

    public Pose3D getAverageBotPose() {
        final int samples = 10;

        double totalX = 0;
        double totalY = 0;
        double totalZ = 0;

        int validSamples = 0;
        Pose3D latestPose = null;

        for (int i = 0; i < samples; i++) {
            LLResult result = robot.limelight.getLatestResult();

            if (result == null || !result.isValid()) {
                continue;
            }

            Pose3D pose = result.getBotpose();

            if (pose == null || pose.getPosition() == null) {
                continue;
            }

            totalX += pose.getPosition().x;
            totalY += pose.getPosition().y;
            totalZ += pose.getPosition().z;

            latestPose = pose;
            validSamples++;
        }

        if (validSamples == 0) {
            return null;
        }

        double avgX = totalX / validSamples;
        double avgY = totalY / validSamples;
        double avgZ = totalZ / validSamples;

        return new Pose3D(
                new Position(
                        latestPose.getPosition().unit,
                        avgX,
                        avgY,
                        avgZ,
                        latestPose.getPosition().acquisitionTime
                ),
                latestPose.getOrientation()
        );
    }
}
