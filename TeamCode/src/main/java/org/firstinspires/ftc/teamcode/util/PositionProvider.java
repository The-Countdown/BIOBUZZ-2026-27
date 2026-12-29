package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;


public class PositionProvider {
    public double
        goalX,
        xMultiplier,
        xShift,
        goalY,
        yMultiplier,
        yShift;

    public PositionProvider() {
        goalX = 0;
        xMultiplier = 0;
        xShift = 0;
        goalY = 0;
        yMultiplier = 0;
        yShift = 0;
    }

    public void getRotatedRobotPose(double newHeading) {
        // Rotate the odPose by the betterIMU offset
        double headingDiff = Math.toRadians(newHeading - Status.currentHeading);
        double newX = Status.currentX * Math.cos(-headingDiff) - Status.currentY * Math.sin(-headingDiff);
        double newY = Status.currentY * Math.cos(-headingDiff) + Status.currentX * Math.sin(-headingDiff);

        Status.currentPose = new Pose2D(DistanceUnit.CM, newX, newY, AngleUnit.DEGREES, newHeading);
        Status.currentX = Status.currentPose.getX(DistanceUnit.CM);
        Status.currentY = Status.currentPose.getY(DistanceUnit.CM);
    }

    public void updateWithPose2D(Pose2D pose){
        Status.currentPose = pose;
        Status.currentX = Status.currentPose.getX(DistanceUnit.CM);
        Status.currentY = Status.currentPose.getY(DistanceUnit.CM);
        Status.currentHeading = Status.currentPose.getHeading(AngleUnit.DEGREES);
        Status.currentVelocityX = -RobotContainer.HardwareDevices.pinpoint.getVelY(DistanceUnit.CM);
        Status.currentVelocityY = RobotContainer.HardwareDevices.pinpoint.getVelX(DistanceUnit.CM);
        Status.currentVelocityHeading = RobotContainer.HardwareDevices.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    }

    public void updateRobotPose() {
        Status.currentPose = HelperFunctions.pinpointToAudienceOrigin(RobotContainer.HardwareDevices.pinpoint.getPosition());
        Status.currentX = Status.currentPose.getX(DistanceUnit.CM) * Constants.System.PINPOINT_X_SCALER;
        Status.currentY = Status.currentPose.getY(DistanceUnit.CM) * Constants.System.PINPOINT_Y_SCALER;
        Status.currentHeading = Status.currentPose.getHeading(AngleUnit.DEGREES) - ((RobotContainer.HardwareDevices.pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES) / 360) * Constants.System.PINPOINT_PER_ROTATION_OFFSET);
        Status.currentVelocityX = -RobotContainer.HardwareDevices.pinpoint.getVelY(DistanceUnit.CM);
        Status.currentVelocityY = RobotContainer.HardwareDevices.pinpoint.getVelX(DistanceUnit.CM);
        Status.currentVelocityHeading = RobotContainer.HardwareDevices.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

        if (Status.useBetterIMU) getRotatedRobotPose(Status.currentHeading); //RobotContainer.HardwareDevices.betterIMU.getHeading());
    }

    public void updateGoalPose(){
        // Update Goal Pose
            // X Values
            xMultiplier = Status.alliance == Constants.Game.ALLIANCE.BLUE ? 1 : -1;
            goalX = xMultiplier * Constants.Game.CELL_POSITION_X;
            xShift = Math.signum(Status.currentY) * Constants.Turret.GOAL_SHIFT_X;
            if (Status.shootOnTheMove) xShift -= Status.currentVelocityX * Constants.Turret.X_VELOCITY_MULTIPLIER;
            xShift += -HelperFunctions.clamp((goalX - Status.currentX) / Constants.Turret.X_THRESHOLD, -1, 1) * Constants.Turret.GOAL_SHIFT_X_AMPLITUDE;

            // Y Values
            goalY = Math.signum(Status.currentY) * Constants.Game.CELL_POSITION_Y ;
            yMultiplier = Math.abs(Math.signum(goalY - Status.currentY) + Math.signum(Status.currentY)) / 2;
            yShift = Math.signum(Status.currentX) * Constants.Turret.GOAL_SHIFT_Y;
            if (Status.shootOnTheMove) yShift -= Status.currentVelocityY * Constants.Turret.Y_VELOCITY_MULTIPLIER;
            yShift += -HelperFunctions.clamp((goalY - Status.currentY) / Constants.Turret.Y_THRESHOLD, -1, 1) * Constants.Turret.GOAL_SHIFT_Y_AMPLITUDE;
            yShift += yMultiplier * (Status.currentY - goalY); // For in between hives

        Status.goalPose = new Pose2D(DistanceUnit.CM, goalX + xShift, goalY + yShift, AngleUnit.DEGREES, 0);
    }

    public void update(){
        updateRobotPose();
        updateGoalPose();
    }
}
