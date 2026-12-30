package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.hardware.LinkedServos;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;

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

    }

    public void wallDown(){

    }
}
