package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
public class LimeLight {
    public Limelight3A limelight;
    private LLResult result;
    private boolean pipelineInUse;
    public double visionOffset;

    public LimeLight(Limelight3A limelight) {
        this.limelight = limelight;
        this.pipelineInUse = false;
    }

    public void update() {
        if (limelight.getLatestResult().isValid()) {
            result = limelight.getLatestResult();
        }
    }

    public boolean hasResult() {
        return result != null;
    }

    public double hiveTrackingOffset() {
        if (hiveNotTippedPipeline()) {
            visionOffset = 0;

//            if (Status.currentY > 0){
//                result.getFiducialResults().removeIf(tag -> tag.getFiducialId() == 30 || tag.getFiducialId() == 31 || tag.getFiducialId() == 32 || tag.getFiducialId() == 33 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45);
//            } else {
//                result.getFiducialResults().removeIf(tag -> tag.getFiducialId() == 34 || tag.getFiducialId() == 35 || tag.getFiducialId() == 36 || tag.getFiducialId() == 37 || tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41);
//            }

            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    visionOffset += tag.getTargetXDegrees();
            }
        }

//        if (visionOffset > 50) {
//            visionOffset = 0;
//        }

        return visionOffset;
    }

    public boolean hiveNotTipped(){
        if (pipelineInUse) {
            return hiveNotTippedPipeline();
        }
        return hiveNotTippedNoPipeline();
    }

    public boolean hiveNotTippedNoPipeline(){
        if (hasResult()) {
            if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45) {
                        return true;
                    } else {
                        return false;
                    }
                }
            } else {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45) {
                        return true;
                    } else {
                        return false;
                    }
                }
            }
        }
        return false;
    }

    public boolean hiveNotTippedPipeline(){
        if (hasResult()) {
            return !result.getFiducialResults().isEmpty();
        }
        return false;
    }

    public void updatePipeline() {
        pipelineInUse = true;

        if (Status.alliance == Constants.Game.ALLIANCE.RED) {
            limelight.pipelineSwitch(0);
        } else if (Status.alliance == Constants.Game.ALLIANCE.BLUE){
            limelight.pipelineSwitch(1);
        } else {
            pipelineInUse = false;
        }

    }
}