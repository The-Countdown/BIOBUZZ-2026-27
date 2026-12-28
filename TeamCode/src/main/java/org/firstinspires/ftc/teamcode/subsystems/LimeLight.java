package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
public class LimeLight {
    public Limelight3A limelight;
    public LLResult result;
    public boolean pipelineInUse;
    public double visionOffset;
    private final RobotContainer robotContainer;
    public int pipelineNum;

    public LimeLight(RobotContainer robotContainer, Limelight3A limelight) {
        this.robotContainer = robotContainer;
        this.limelight = limelight;
        this.pipelineInUse = false;
        this.result = null;
        this.visionOffset = 0;
    }

    public void update() {
        result = limelight.getLatestResult();
    }

    public boolean hasResult() {
        if(result != null){
            return result.isValid();
        } else {
            return false;
        }
    }

    public double hiveTrackingOffset() {
        if (hasResult()){
            if (result.getFiducialResults().size() >= 3) {
                visionOffset = 0;

                if (Status.currentY > 0) {
                    result.getFiducialResults().removeIf(tag -> tag.getFiducialId() == 30 || tag.getFiducialId() == 31 || tag.getFiducialId() == 32 || tag.getFiducialId() == 33 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45);
                } else {
                    result.getFiducialResults().removeIf(tag -> tag.getFiducialId() == 34 || tag.getFiducialId() == 35 || tag.getFiducialId() == 36 || tag.getFiducialId() == 37 || tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41);
                }
//                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
//                        visionOffset += tag.getTargetXDegrees();
//                }

                visionOffset = result.getTx();

                if (robotContainer.turret.turretPDF.error > 20) {
                    return 0;
                } else {
                    return robotContainer.turret.angleToMotor(visionOffset) - robotContainer.turret.turretPDF.error;
                }
            }
        }

        return visionOffset;
    }

    public boolean hiveTipped(){
        if (pipelineInUse) {
            return hiveTippedPipeline();
        }
//        return hiveTippedNoPipeline();
        return true;
    }

    public boolean hiveTippedNoPipeline(){
        if (hasResult()) {
            if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45) {
                        return false;
                    } else {
                        return true;
                    }
                }
            } else {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    if (tag.getFiducialId() == 38 || tag.getFiducialId() == 39 || tag.getFiducialId() == 40 || tag.getFiducialId() == 41 || tag.getFiducialId() == 42 || tag.getFiducialId() == 43 || tag.getFiducialId() == 44 || tag.getFiducialId() == 45) {
                        return false;
                    } else {
                        return true;
                    }
                }
            }
        }
        return true;
    }

    public boolean hiveTippedPipeline(){
        if (hasResult()) {
            return result.getFiducialResults().isEmpty();
        }
        return true;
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