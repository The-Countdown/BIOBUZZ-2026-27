package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.hardware.BetterServo;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

public class Proboscis extends RobotContainer.HardwareDevices {
    private final RobotContainer robotContainer;
    private final BetterServo proboscisServo;
    public Proboscis(RobotContainer robotContainer, BetterServo proboscisServo) {
        this.robotContainer = robotContainer;
        this.proboscisServo = proboscisServo;
    }

    public void update() {
        if (robotContainer.driverController.leftBumper.wasJustPressed() || robotContainer.operatorController.leftBumper.wasJustPressed()) {
            Status.proboscisDown = !Status.proboscisDown;
        }

        double pos = proboscisServo.getPosition();

        if (pos != Constants.Proboscis.UP || pos != Constants.Proboscis.DOWN) {
            if (Status.proboscisDown) {
                down();
            } else {
                up();
            }
        }
    }

    // This is for manual control
    public void setPosition(double position) {
        proboscisServo.updateSetPosition(HelperFunctions.clamp(position, Constants.Proboscis.UP, Constants.Proboscis.DOWN));
//        Status.proboscisDown = false;
    }

    public void down(){
        setPosition(Constants.Proboscis.DOWN);
        Status.proboscisDown = true;
    }

    public void up() {
        setPosition(Constants.Proboscis.UP);
    }

    public void hitFlower() {
        setPosition(Constants.Proboscis.HIT_FLOWER);
        robotContainer.delayedActionManager.schedule(() -> down(), Constants.Robot.SERVO_POSITION_CHANGE_TIME);
    }
}
