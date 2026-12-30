// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.*;
import com.pedropathing.api.*;
import com.pedropathing.math.*;
import com.pedropathing.paths.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.main.Constants;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.util.ElapsedTime;

// Our Imports
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

public class Paths {

    // Objects that need initialising
        private Follower follower;
        private TelemetryManager panelsTelemetry; // Panels Telemetry instance
        private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
        private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
        boolean holding = false;
        ElapsedTime pathTimer = new ElapsedTime();
        int pathNumber = 1;

    // Poses
    Pose2D pos = new Pose2D(DistanceUnit.CM, -81, -164, AngleUnit.DEGREES, -90);
public Pose
    upHiveStart = poseFactory.of(40, 7.4, 180),
    startParkSide = poseFactory.of(35.3, 133, 90),
    startHiveSide = poseFactory.of(58.73, 133.4, 90),
    startForPushZaRobot = poseFactory.of(10.5, 52, -90),
    moveForPushZaRobot = poseFactory.of(13, 52, -90),
    shootingUpHive = poseFactory.of(40, 9, 180),
    shootingUpHivePose2 = poseFactory.of(36, 24, 90),
    beforeGarden = poseFactory.of(20, 7, 180),
    garden = poseFactory.of(10.5, 7, 180),
    hiveAllignmentLower = poseFactory.of(36, 120, 90),
    frontSideFlower = poseFactory.of(36, 48, 90),
    inSideFlower = poseFactory.of(17, 48, 180),
    outSideFlower = poseFactory.of(20.2, 48, 180),
    shootDownHive = poseFactory.of(48, 120, 90),
    inTopFlower = poseFactory.of(48, 127.1, 90),
    outTopFlower = poseFactory.of(48, 126.7, 90),
    grabAllianceBalls = poseFactory.of(10, 79, 90),
    grabAllianceBallsControl1 = poseFactory.of(0, 52, 0),
    parkCenter = poseFactory.of(12, 90, 90),
    parkWall = poseFactory.of(12, 120, 90);

    // Path methods
    public Path UHS_SUH() {
        return line(upHiveStart, shootingUpHive).constant(upHiveStart.heading());
    }
    public Path SUH_BG() {
        return line(shootingUpHive, beforeGarden).constant(beforeGarden.heading());
    }
    public Path BG_G() {
        return line(beforeGarden, garden).constant(garden.heading());
    }
    public Path G_SUH() {
        return line(garden, shootingUpHive).constant(shootingUpHive.heading());
    }
    public Path G_FSF() {
        return line(garden, frontSideFlower).constant(frontSideFlower.heading());
    }
    public Path SUH_FSF() {
        return line(shootingUpHive, frontSideFlower).constant(frontSideFlower.heading());
    }
    public Path FSF_ISF() {
        return line(frontSideFlower, inSideFlower).constant(inSideFlower.heading());
    }
    public Path ISF_OSF() {
        return line(inSideFlower, outSideFlower).constant(outSideFlower.heading());
    }
    public Path OSF_ISF() {
        return line(outSideFlower, inSideFlower).constant(inSideFlower.heading());
    }
    public Path ISF_FSF() {
        return line(inSideFlower, frontSideFlower).constant(frontSideFlower.heading());
    }
    public Path FSF_SUH() {
        return line(frontSideFlower, shootingUpHive).constant(shootingUpHive.heading());
    }

    public Path SUH_ISF() {
        return curve(shootingUpHive, frontSideFlower, inSideFlower).constant(shootingUpHive.heading());
    }

    public Path FSF_SUHP2() {
        return line(frontSideFlower, shootingUpHivePose2).reverseTangent();
    }

    public Path GAB_SUHP2() {
        return line(grabAllianceBalls, shootingUpHivePose2).reverseTangent();
    }

    public Path FSF_BG() {
        return line(frontSideFlower, beforeGarden).constant(beforeGarden.heading());
    }

    public Path OSF_FSF() {
        return line(outSideFlower, frontSideFlower).constant(frontSideFlower.heading());
    }

    public Path FSF_SDH() {
        return curve(frontSideFlower, hiveAllignmentLower, shootDownHive).constant(shootDownHive.heading());
    }

    public Path SDH_FSF() {
        return curve(shootDownHive, hiveAllignmentLower, frontSideFlower).constant(shootDownHive.heading());
    }

    public Path SDH_ITF() {
        return line(shootDownHive, inTopFlower).constant(inTopFlower.heading());
    }

    public Path ITF_OTF() {
        return line(inTopFlower, outTopFlower).constant(outTopFlower.heading());
    }

    public Path OTF_ITF() {
        return line(outTopFlower, inTopFlower).constant(inTopFlower.heading());
    }
    public Path ITF_SDH() {
        return line(inTopFlower, shootDownHive).constant(shootDownHive.heading());
    }
    public Path OTF_SDH() {
        return line(outTopFlower, shootDownHive).constant(shootDownHive.heading());
    }

    public Path SDH_PW() {
        return line(shootDownHive, parkWall).constant(parkWall.heading());
    }

    public Path SDH_HAL() {
        return line(shootDownHive, hiveAllignmentLower).constant(hiveAllignmentLower.heading());
    }

    public Path FSF_GAB() {
        return curve(frontSideFlower, grabAllianceBallsControl1, grabAllianceBalls).constant(grabAllianceBalls.heading());
    }

    public Path GAB_FSF() {
        return curve(grabAllianceBalls, grabAllianceBallsControl1, frontSideFlower).constant(grabAllianceBalls.heading());
    }

    public Path HAL_FSF() {
        return line(hiveAllignmentLower, frontSideFlower).constant(frontSideFlower.heading());
    }

    public Path HAL_PW() {
        return line(hiveAllignmentLower, parkWall).constant(parkWall.heading());
    }

    public Path FSF_PC() {
        return curve(frontSideFlower,grabAllianceBallsControl1, parkCenter).constant(frontSideFlower.heading());
    }

    public Path SFPZR_MFPZR() {
        return line(startForPushZaRobot, moveForPushZaRobot).constant(moveForPushZaRobot.heading());
    }

    public Path MFPZR_PC() {
        return line(moveForPushZaRobot, parkCenter).constant(parkCenter.heading());
    }

    public Path SHS_SDH() {
        return line(startHiveSide, shootDownHive).constant(shootDownHive.heading());
    }

    public Path SPS_PW() {
        return line(startParkSide, parkWall).constant(parkWall.heading());
    }

    public void init() { // runs when the init is pressed on the driver station
        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            upHiveStart = HelperFunctions.mirrorPoseAboutOrigin(upHiveStart);
            startParkSide = HelperFunctions.mirrorPoseAboutOrigin(startParkSide);
            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
            startHiveSide = HelperFunctions.mirrorPoseAboutOrigin(startHiveSide);
            startForPushZaRobot = HelperFunctions.mirrorPoseAboutOrigin(startForPushZaRobot);
            moveForPushZaRobot = HelperFunctions.mirrorPoseAboutOrigin(moveForPushZaRobot);
            shootingUpHive = HelperFunctions.mirrorPoseAboutOrigin(shootingUpHive);
            shootingUpHivePose2 = HelperFunctions.mirrorPoseAboutOrigin(shootingUpHivePose2);
            hiveAllignmentLower = HelperFunctions.mirrorPoseAboutOrigin(hiveAllignmentLower);
            frontSideFlower = HelperFunctions.mirrorPoseAboutOrigin(frontSideFlower);
            inSideFlower = HelperFunctions.mirrorPoseAboutOrigin(inSideFlower);
            outSideFlower = HelperFunctions.mirrorPoseAboutOrigin(outSideFlower);
            shootDownHive = HelperFunctions.mirrorPoseAboutOrigin(shootDownHive);
            inTopFlower = HelperFunctions.mirrorPoseAboutOrigin(inTopFlower);
            outTopFlower = HelperFunctions.mirrorPoseAboutOrigin(outTopFlower);
            grabAllianceBallsControl1 = HelperFunctions.mirrorPoseAboutOrigin(grabAllianceBallsControl1);
            grabAllianceBalls = HelperFunctions.mirrorPoseAboutOrigin(grabAllianceBalls);
            parkCenter = HelperFunctions.mirrorPoseAboutOrigin(parkCenter);
            parkWall = HelperFunctions.mirrorPoseAboutOrigin(parkWall);
        }
    }
}
