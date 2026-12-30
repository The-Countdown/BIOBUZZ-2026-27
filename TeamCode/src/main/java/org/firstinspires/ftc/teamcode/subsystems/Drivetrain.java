package org.firstinspires.ftc.teamcode.subsystems;

import androidx.appcompat.widget.ThemedSpinnerAdapter;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.hardware.BetterDcMotor;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

public class Drivetrain {
    private final RobotContainer robotContainer;
    private final BetterDcMotor leftFront;
    private final BetterDcMotor rightFront;
    private final BetterDcMotor leftBack;
    private final BetterDcMotor rightBack;
    private double lastTime;
    public double[] driveOutputs = {0,0};
    public double[] driveTargets = {0,0};
    public double[] lastDriveOutputs = {0,0};
    private double x;
    private double y;
    private double rx;


    public Drivetrain(RobotContainer robotContainer, BetterDcMotor leftFront, BetterDcMotor rightFront, BetterDcMotor leftBack, BetterDcMotor rightBack) {
        this.robotContainer = robotContainer;
        this.leftFront = leftFront;
        this.rightFront = rightFront;
        this.leftBack = leftBack;
        this.rightBack = rightBack;

        this.x = 0;
        this.y = 0;
        this.rx = 0;

        leftFront.start();
        rightFront.start();
        leftBack.start();
        rightBack.start();
    }

    public void update(){
        if (robotContainer.driverController.circle.wasJustPressed() || robotContainer.operatorController.circle.wasJustPressed()) {
            setRobotPose(Constants.Game.ORIGIN);
        } else if (robotContainer.driverController.triangle.wasJustPressed() || robotContainer.operatorController.triangle.wasJustPressed()) {
            Pose2D resetPose = Status.alliance == Constants.Game.ALLIANCE.BLUE ? Constants.Game.FLOWER_RESET_POSE : HelperFunctions.mirrorPose2DAboutOrigin(Constants.Game.FLOWER_RESET_POSE);
            setRobotPose(resetPose);
        } else if (robotContainer.driverController.square.wasJustPressed() || robotContainer.operatorController.ps.wasJustPressed()){
            Pose2D resetPose = Status.proboscisDown ? Constants.Game.PROBOSCIS_RESET_POSE : Constants.Game.CORNER_RESET_POSE;
            resetPose = Status.alliance == Constants.Game.ALLIANCE.BLUE ? resetPose : HelperFunctions.mirrorPose2DAboutOrigin(resetPose);

            setRobotPose(resetPose);
        } else if (robotContainer.driverController.share.wasJustPressed()){
            Pose2D resetPose = new Pose2D(DistanceUnit.CM, Status.currentX, 167, AngleUnit.DEGREES, Status.currentHeading);
            setRobotPose(HelperFunctions.audienceOriginToPinpoint(resetPose));
        } else if (robotContainer.driverController.options.wasJustPressed()) {
            Pose2D resetPose = new Pose2D(DistanceUnit.CM, 167, Status.currentY, AngleUnit.DEGREES, Status.currentHeading);
            setRobotPose(HelperFunctions.audienceOriginToPinpoint(resetPose));
        }
    }

    public void setRobotPose(Pose2D pose){
        RobotContainer.HardwareDevices.pinpoint.setPosition(pose);
//            RobotContainer.HardwareDevices.betterIMU.resetAngle();
        robotContainer.driverController.rumble(350);
        robotContainer.operatorController.rumble(350);
    }

    public void parkingCheck(){
        if (Math.abs(y) < 0.1 && Math.abs(x) < 0.1 && Math.abs(rx) < 0.1) {
            Status.parked = true;
        }
    }

    public void driveJoystickUpdate() {

        double current = getCurrent();
        double currentMultiplier = current > 15 ? 14/current : 1;
        double voltageMultiplier = robotContainer.controlHubVoltage < 11.5 ? 12 / robotContainer.controlHubVoltage : 1;
        y = -joystickScaler(robotContainer.driverController.leftStickY()) * currentMultiplier * voltageMultiplier;
        x = -joystickScaler(robotContainer.driverController.leftStickX()) * currentMultiplier * voltageMultiplier;
        rx = -(joystickRotationScaler(robotContainer.driverController.rightStickX()) * currentMultiplier * voltageMultiplier) * Constants.Control.ROTATION_SCALER;

        double currentTime = System.currentTimeMillis()/1000.0;
        double dt = currentTime - lastTime;
        double maxAcceleration = dt * Constants.Control.MAX_DRIVE_ACCELERATION;

        for (int i = 0; i < 2; i++){
            driveTargets[i] = i == 0 ? y : x;
            double powerError = driveTargets[i] - lastDriveOutputs[i];
            if (Math.signum(powerError) == Math.signum(driveTargets[i]) && Math.signum(driveTargets[i]) != 0) {
                double delta = Math.copySign(Math.min(powerError, maxAcceleration), powerError);
                driveOutputs[i] += delta;
            } else {
                driveOutputs[i] = driveTargets[i];
            }
        }

        y = driveOutputs[0];
        x = driveOutputs[1];

        lastTime = currentTime;
        lastDriveOutputs = driveOutputs;

        if (!Status.parked && Math.abs(y) < 0.1 && Math.abs(x) < 0.1 && Math.abs(rx) < 0.1) {
//            robotContainer.delayedActionManager.schedule(() -> parkingCheck(), 500);
            parkingCheck();
        } else if (Status.parked) {
            Status.parked = false;
        }

        if (Status.wingsDown){
            double leftPower = y + rx;
            double rightPower = y - rx;

            leftFront.setPower(leftPower);
            leftBack.setPower(leftPower);

            rightFront.setPower(rightPower);
            rightBack.setPower(rightPower);

            return;
        }

        double denominator;
        double leftFrontPower;
        double rightFrontPower;
        double leftBackPower;
        double rightBackPower;

        if (robotContainer.driverController.ps.wasJustPressed()){
            Status.fieldOriented = !Status.fieldOriented;
        }

        if (Status.fieldOriented) {
            double rotX;
            double rotY;
            if (Status.alliance == Constants.Game.ALLIANCE.RED) {
                rotX = x * Math.cos(-Math.toRadians(Status.currentHeading + 90)) - y * Math.sin(-Math.toRadians(Status.currentHeading + 90));
                rotY = x * Math.sin(-Math.toRadians(Status.currentHeading + 90)) + y * Math.cos(-Math.toRadians(Status.currentHeading + 90));
            } else {
                rotX = x * Math.cos(-Math.toRadians(Status.currentHeading - 90)) - y * Math.sin(-Math.toRadians(Status.currentHeading - 90));
                rotY = x * Math.sin(-Math.toRadians(Status.currentHeading - 90)) + y * Math.cos(-Math.toRadians(Status.currentHeading - 90));
            }

            denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            leftFrontPower = (rotY + rotX + rx) / denominator;
            rightFrontPower = (rotY - rotX - rx) / denominator;
            leftBackPower = (rotY - rotX + rx) / denominator;
            rightBackPower = (rotY + rotX - rx) / denominator;
        } else {
            denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            leftFrontPower = (y + x + rx) / denominator;
            rightFrontPower = (y - x - rx) / denominator;
            leftBackPower = (y - x + rx) / denominator;
            rightBackPower = (y + x - rx) / denominator;
        }

            leftFrontPower = Math.abs(leftFrontPower) < 0.1 ? 0 : leftFrontPower;
            rightFrontPower = Math.abs(rightFrontPower) < 0.1 ? 0 : rightFrontPower;
            leftBackPower = Math.abs(leftBackPower) < 0.1 ? 0 : leftBackPower;
            rightBackPower = Math.abs(rightBackPower) < 0.1 ? 0 : rightBackPower;


            leftFront.setPower(leftFrontPower);
            rightFront.setPower(rightFrontPower);
            leftBack.setPower(leftBackPower);
            rightBack.setPower(rightBackPower);
    }

    /**
     * This function scales the power of the joystick to follow a curve, so that it allows for finer adjustments.
     * It allows for changes to the curve with the constant JOYSTICK_SCALER_EXPONENT.
     * @param input the input from the joystick
     * @return the scaled power
     */
    public double joystickScaler(double input) {
        return Math.pow(Math.abs(input), Constants.Control.JOYSTICK_SCALER_EXPONENT) * Math.signum(input);
    }

    public double joystickRotationScaler(double input) {
        return Math.pow(Math.abs(input), Constants.Control.JOYSTICK_ROTATION_SCALER_EXPONENT) * Math.signum(input);
    }

    public double getPower(){
        return leftBack.getPower() + leftFront.getPower() + leftBack.getPower() + rightBack.getPower();
    }

    public double getCurrent(){
        return leftBack.getCurrent(CurrentUnit.AMPS) + leftFront.getCurrent(CurrentUnit.AMPS) + rightFront.getCurrent(CurrentUnit.AMPS) + rightBack.getCurrent(CurrentUnit.AMPS);
    }
}
