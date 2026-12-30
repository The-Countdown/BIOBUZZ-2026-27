package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.hardware.BetterServo;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

public class Hood extends RobotContainer.HardwareDevices {
    private final RobotContainer robotContainer;
    private final BetterServo hoodServo;
    public Hood(RobotContainer robotContainer, BetterServo hoodServo) {
        this.robotContainer = robotContainer;
        this.hoodServo = hoodServo;
    }
    public void setPos(double pos) {
        hoodServo.updateSetPosition(HelperFunctions.clamp(pos, Constants.Hood.MIN_SERVO, Constants.Hood.MAX_SERVO));
    }

    public void update() {
        setPos(HelperFunctions.tableInterpolate(Constants.Flywheel.SPEED_TABLE_DISTANCES, Constants.Hood.POSITION_TABLE, HelperFunctions.disToGoal()));
    }
}
