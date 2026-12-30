package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.hardware.BetterDcMotor;
import org.firstinspires.ftc.teamcode.hardware.BetterServo;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;
import org.firstinspires.ftc.teamcode.util.TurretPDF;

public class Turret extends RobotContainer.HardwareDevices {
    private final RobotContainer robotContainer;
    private final BetterDcMotor turretMotor;
    public final BetterServo hoodServo;
    public TurretPDF turretPDF;
    public double currentPosition;
    private double targetPosition;
    public double targetPositionDegrees;
    private double manualTurretPos;
    public double turretAngleOffset;
    private double goalAngle;
    public double errorTicks;
    public double angleToFaceGoal;
    public double lastAngleToFaceGoal;
    public double turretPDFOutput;
    public double angleDiff;

    public Turret(RobotContainer robotContainer, BetterServo hoodServo, BetterDcMotor turretMotor) {
        this.robotContainer = robotContainer;
        this.hoodServo = hoodServo;
        this.turretMotor = turretMotor;
        this.turretPDF = new TurretPDF();
        this.turretPDFOutput = 0;
        this.targetPosition = 0;
        this.manualTurretPos = 0;
        this.turretAngleOffset = 0;
        this.errorTicks = 0;
        this.angleDiff = 0;
        this.currentPosition = turretMotor.getCurrentPosition();

        flywheelMotorLeader.start();
        flywheelMotorFollower.start();
        turretMotor.start();
    }

    public void update(boolean teleop, boolean tuner) {
        currentPosition = turretMotor.getCurrentPosition() - Status.turretZeroOffset;
        errorTicks = currentPosition - angleToMotor(absolutePositionDegrees());

        if (robotContainer.operatorController.options.wasJustPressed()) {
            Status.turretZeroOffset += errorTicks - Math.min(((angleToMotor(Math.signum(errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE * errorTicks)) / 10), Math.signum(errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE);
        }

        if (robotContainer.operatorController.share.wasJustPressed()) {
            turretAngleOffset = robotContainer.limeLight.hiveTrackingOffset();
        }

        if (Status.currentY < 0) {
            goalAngle = 180;
        } else {
            goalAngle = 0;
        }

        if (teleop) {

            if (robotContainer.operatorController.dpadLeft.wasJustPressed()) {
                Status.turretZeroOffset -= 7;
            }

            if (robotContainer.operatorController.dpadRight.wasJustPressed()) {
                Status.turretZeroOffset += 7;
            }

            if (robotContainer.operatorController.dpadRight.isHeldFor(0.5) || robotContainer.operatorController.dpadLeft.isHeldFor(0.5)) {
                Status.turretZeroOffset -= turretAngleOffset;
                turretAngleOffset = 0;
            }

            // Manual Turret Hood
//            if (robotContainer.operatorController.triangle.wasJustPressed()) {
//                double targetHoodPos = robotContainer.turret.hoodServo.getPosition() == Constants.Turret.HOOD_PRESETS[2]  ? Constants.Turret.HOOD_PRESETS[0] : Constants.Turret.HOOD_PRESETS[1];
//                robotContainer.turret.hood.setPos(targetHoodPos);
//            }

            if (robotContainer.operatorController.dpadRight.isHeldFor(1.5) || robotContainer.operatorController.dpadLeft.isHeldFor(1.5)){
                Status.manualControl = !Status.manualControl;
            }

            // Turret turn - Right stick X
             if (Status.manualControl && robotContainer.operatorController.rightStickX() != 0) {
                 // Manual turret turning
                 manualTurretPos -= robotContainer.operatorController.rightStickX() != 0 ? (Constants.Turret.SPEED_FACTOR * robotContainer.CURRENT_LOOP_TIME_MS) * robotContainer.operatorController.rightStickX() : 0;
                 manualTurretPos = HelperFunctions.clamp(manualTurretPos, Constants.Turret.MIN_ANGLE, Constants.Turret.MAX_ANGLE);
                 robotContainer.turret.setTargetAngle(manualTurretPos);
             } else if (!Status.manualControl) {
                 robotContainer.turret.pointAtGoal();
             }
        } else if (!tuner){
            robotContainer.turret.pointAtGoal();
        } else {
            goToTarget();
        }

        lastAngleToFaceGoal = angleToFaceGoal;
    }

    public double getTargetPosition(){ return targetPosition;}

    public double getTargetPositionDegrees(){return targetPositionDegrees;}

    public void setTargetAngle(double angleInDegrees) {
        targetPositionDegrees = HelperFunctions.normalizeAngle(angleInDegrees);
        goToTarget();
    }

    public void goToTarget(){
        targetPositionDegrees = HelperFunctions.normalizeAngle(targetPositionDegrees);

        targetPosition = angleToMotor(targetPositionDegrees);

        double position = HelperFunctions.clamp(targetPosition, Constants.Turret.MIN_MOTOR , Constants.Turret.MAX_MOTOR );

        turretPDFOutput = Status.shootOnTheMove ? turretPDF.calculate(position, currentPosition, Status.currentVelocityHeading) : turretPDF.calculate(position, currentPosition, 0);

        turretMotor.updateSetPower(turretPDFOutput);
    }

    public double angleToMotor(double angle) {
        return ((HelperFunctions.normalizeAngle(angle) + 180) / Constants.Turret.DEGREES_PER_TICK) + Constants.Turret.MIN_MOTOR;
    }

    public double motorToAngle(double motorTicks) {
        return HelperFunctions.normalizeAngle(motorTicks * Constants.Turret.DEGREES_PER_TICK);
    }

    public double getPosition() {
        return currentPosition;
    }

    public double getPositionDegrees() {
        return motorToAngle(currentPosition);
    }
    public double absolutePositionDegrees() {
        return -HelperFunctions.normalizeAngle(((RobotContainer.HardwareDevices.absoluteEncoder.getVoltage() / 1.024) * 360) + 180 + Constants.Turret.ABSOLUTE_ENCODER_OFFSET);
    }

    public void pointAtGoal() {

        double xDiff = (Status.goalPose.getX(DistanceUnit.CM) - Status.currentX);
        double yDiff = (Status.goalPose.getY(DistanceUnit.CM) - Status.currentY);

        angleToFaceGoal = 90 * Math.signum(xDiff) -(Math.atan2(yDiff, xDiff) * (180 / Math.PI)) + Status.currentHeading;
        angleDiff = 90 * Math.signum(xDiff) - (Math.atan2(robotContainer.positionProvider.goalX - Status.currentX, robotContainer.positionProvider.goalY - Status.currentY) * (180 / Math.PI)) + Status.currentHeading;

        setTargetAngle(HelperFunctions.normalizeAngle(angleToFaceGoal + turretAngleOffset));
    }

    public boolean atTarget() {
        return Math.abs(getPosition() - targetPosition) < Constants.Turret.TOLERANCE_TICKS;
    }

    public double getCurrent(){
        return turretMotor.getCurrent(CurrentUnit.AMPS);
    }
    public class Hood {
        public void setPos(double pos) {
            hoodServo.updateSetPosition(HelperFunctions.clamp(pos, Constants.Hood.MIN_SERVO, Constants.Hood.MAX_SERVO));
        }

        public void update() {
            robotContainer.turret.hood.setPos(HelperFunctions.tableInterpolate(Constants.Flywheel.SPEED_TABLE_DISTANCES, Constants.Hood.POSITION_TABLE, HelperFunctions.disToGoal()));
        }
    }
    public final Hood hood = new Hood();
}


