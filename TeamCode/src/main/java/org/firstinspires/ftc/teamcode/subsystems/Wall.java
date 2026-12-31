package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.hardware.LinkedServos;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

public class Wall {
    RobotContainer robotContainer;
    LinkedServos wallServos;
    public Wall(RobotContainer robotContainer, LinkedServos wallServos){
        this.robotContainer = robotContainer;
        this.wallServos = wallServos;
    }

    public void update(){
        if (robotContainer.driverController.dpadUp.wasJustPressed()) {
            Status.wallDown = !Status.wallDown;
            if (Status.wallDown) {
                wallDown();
            } else {
                wallUp();
            }
        }
    }

    public void wallUp(){
        setPower(1);
        robotContainer.delayedActionManager.schedule(() -> setPower(0), 1000);
    }

    public void wallDown(){
        setPower(-1);
        robotContainer.delayedActionManager.schedule(() -> setPower(0), 1000);
    }

    public void setPower(double power){
        //power = (int) Math.round(((HelperFunctions.clamp(power, -1, 1) + 1) / 2) * 255);
        wallServos.setPower(power);
    }
}
