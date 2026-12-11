//package org.firstinspires.ftc.teamcode.subsystems;
//
//import com.qualcomm.hardware.limelightvision.LLFieldMap;
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.hardware.limelightvision.LLResultTypes;
//import com.qualcomm.hardware.limelightvision.Limelight3A;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//import org.firstinspires.ftc.teamcode.main.Constants;
//import org.firstinspires.ftc.teamcode.main.RobotContainer;
//import org.firstinspires.ftc.teamcode.main.Status;
//import org.firstinspires.ftc.teamcode.util.HelperFunctions;
//import org.firstinspires.ftc.teamcode.util.LimeLightInfo;
//
//public class LimelightLogic {
//    private RobotContainer robotContainer;
//    private Telemetry telemetry;
//    public Limelight3A limelight;
//    private LLResult result;
//
//    public LimelightLogic(RobotContainer robot, Telemetry telemetry, Limelight3A limelight) {
//        this.robotContainer = robot;
//        this.telemetry = telemetry;
//        this.limelight = limelight;
//
//        LLFieldMap field = new LLFieldMap();
//    }
//
//    public void update() {
//        if (limelight.getLatestResult().isValid()) {
//            result = limelight.getLatestResult();
////             if (Status.motif == null) findMotif();
////             if (Status.alliance == null) findAlliance();
////             if (Status.motif != null) {
////                 result.getFiducialResults().removeIf(tag -> tag.getFiducialId() == 21 || tag.getFiducialId() == 22 || tag.getFiducialId() == 23);
//
//            // Limelight position Updater
////                 RobotContainer.HardwareDevices.pinpoint.setPosition(logicBotPoseCM().pose);
//
//            // Turret tracking fallback
////                 pointAtGoal();
////
//        }
//    }
//
//    public boolean hasResult() {
//        if (result == null) {
//            return false;
//        } else {
//            return true;
//        }
//    }
//
//    @Deprecated
//    public Constants.Game.MOTIF checkMotif(LLResultTypes.FiducialResult aprilTag) {
//        if (aprilTag.getFiducialId() == 21) {
//            return Constants.Game.MOTIF.GPP;
//        } else if (aprilTag.getFiducialId() == 22) {
//            return Constants.Game.MOTIF.PGP;
//        } else if (aprilTag.getFiducialId() == 23) {
//            return Constants.Game.MOTIF.PPG;
//        }
//        return null;
//    }
//
//    // @Deprecated
//    // public void findMotif() {
//    //     for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
//    //         if (checkMotif(tag) != null) {
//    //             Status.motif = checkMotif(tag);
//    //             switch(Status.motif){
//    //                 case PPG:
//    //                     Status.ballsToShootOrder[0] = 0;
//    //                     Status.ballsToShootOrder[1] = 0;
//    //                     Status.ballsToShootOrder[2] = 1;
//    //                     break;
//    //                 case PGP:
//    //                     Status.ballsToShootOrder[0] = 0;
//    //                     Status.ballsToShootOrder[1] = 1;
//    //                     Status.ballsToShootOrder[2] = 0;
//    //                     break;
//    //                 case GPP:
//    //                     Status.ballsToShootOrder[0] = 1;
//    //                     Status.ballsToShootOrder[1] = 0;
//    //                     Status.ballsToShootOrder[2] = 0;
//    //                     break;
//    //                 default:
//    //                     break;
//    //             }
//    //
//    //             robotContainer.addRetainedTelemetry("Motif Found", checkMotif(tag));
//    //         }
//    //     }
//    // }
//
//    public Constants.Game.ALLIANCE checkAlliance(LLResultTypes.FiducialResult aprilTag) {
//        if (aprilTag.getFiducialId() == 20) {
//            return Constants.Game.ALLIANCE.BLUE;
//        } else if (aprilTag.getFiducialId() == 24) {
//            return Constants.Game.ALLIANCE.RED;
//        } else
//            return null;
//    }
//
//    public void findAlliance() {
//        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
//            if (checkMotif(tag) != null) {
//                Status.alliance = checkAlliance(tag);
//                robotContainer.addEventTelemetry("Alliance Found", checkAlliance(tag));
//            }
//        }
//    }
//
//    public void limelightLocalization() {
//        if (limelight.getLatestResult() != null) {
//            RobotContainer.HardwareDevices.pinpoint.setPosY(-limelight.getLatestResult().getBotpose_MT2().getPosition().y * 100, DistanceUnit.CM);
//            RobotContainer.HardwareDevices.pinpoint.setPosX(-limelight.getLatestResult().getBotpose_MT2().getPosition().x * 100, DistanceUnit.CM);
//        }
//
//        // * look at april tag give pose2d (for initialization)
//        // track april tag constantly (with offset) (with turret)
//        // * look at random thing for color combo
//        // drive to function with offset options
//        // * get alliance
//
//        //ID 21 GPP
//        //ID 22 PGP
//        //ID 23 PPG
//        //ID 20 BLEU
//        //ID 24 RED
//
//    }
//
//    public void pointAtGoal() {
//        if (Status.alliance == Constants.Game.ALLIANCE.RED) {
//            limelight.pipelineSwitch(0);
//        } else {
//            limelight.pipelineSwitch(1);
//        }
//        LLResult results = limelight.getLatestResult();
//
//        if (results != null) {
//            double tx = results.getTx();
//
//            robotContainer.turret.setTargetAngle((tx * Constants.Turret.LIMELIGHT_TX_MULTIPLIER) + RobotContainer.HardwareDevices.betterIMU.getAngle());
//        } else {
//            robotContainer.turret.pointAtGoal();
//        }
//    }
//}