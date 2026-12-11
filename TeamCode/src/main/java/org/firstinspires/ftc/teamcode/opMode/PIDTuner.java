package org.firstinspires.ftc.teamcode.opMode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.hardware.GamepadWrapper;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "PID Tuner", group = "Tuner")
@Configurable
public class PIDTuner extends OpMode {
    private RobotContainer robotContainer;
    private TelemetryManager panelsTelemetry;

    public double
        target,
        crossValue = 1,
        circleValue = 1,
        squareValue = 1,
        triangleValue = 1,
        increment = 0;
    public enum Buttons{
        cross, circle, triangle, square, none
    }

    Buttons selectedButton;
    public int
        PIDNum,
        maxPIDNum = 2;
    public boolean
            PIDActive,
            setup,
            setupText;

    @Override
    public void init() {
        try {
            robotContainer = new RobotContainer(this);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
        robotContainer.init();
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels
        selectedButton = Buttons.none;
    }

    public void toButton(double value){
        switch (selectedButton) {
            case none:
            case cross: crossValue *= value; break;
            case circle: circleValue *= value; break;
            case square: squareValue *= value; break;
            case triangle: triangleValue *= value; break;
            default:
        }
    }

    @Override
    public void init_loop() {
        robotContainer.initLoop();
    }

    @Override
    public void start() {
        Status.opModeIsActive = true;
        robotContainer.start(this, true);
        Status.isDrivingActive = true;
        Status.debugMode = true;
        setup = true;
        setupText = true;
    }

    @Override
    public void loop() {
        robotContainer.update(Constants.System.OPMODE.TUNER);

        if (robotContainer.driverController.ps.wasJustPressed() || robotContainer.operatorController.ps.wasJustPressed()){
            setup = !setup;
        }

        if (setup){
            // Button selection
            if (robotContainer.driverController.cross.wasJustPressed() || robotContainer.operatorController.cross.wasJustPressed()){
                selectedButton = Buttons.cross;
            }
            if (robotContainer.driverController.circle.wasJustPressed() || robotContainer.operatorController.circle.wasJustPressed()){
                selectedButton = Buttons.circle;
            }
            if (robotContainer.driverController.square.wasJustPressed() || robotContainer.operatorController.square.wasJustPressed()){
                selectedButton = Buttons.square;
            }
            if (robotContainer.driverController.triangle.wasJustPressed() || robotContainer.operatorController.triangle.wasJustPressed()){
                selectedButton = Buttons.triangle;
            }

            // Value Assignment

            if (robotContainer.driverController.dpadUp.wasJustPressed() || robotContainer.operatorController.dpadUp.wasJustPressed()){
                toButton(10);
            }

            if (robotContainer.driverController.dpadDown.wasJustPressed() ||robotContainer.operatorController.dpadDown.wasJustPressed()){
                toButton(0.1);
            }

            if (robotContainer.driverController.options.wasJustPressed() || robotContainer.operatorController.options.wasJustPressed()){
                setupText = false;
            }

            panelsTelemetry.addLine("This opmode will allow you to set targets on the fly for easy tuning using panels");
            panelsTelemetry.addLine("");
            if (setupText) {
                panelsTelemetry.addLine("to change target press a button to set increment then use dpad up / down to increase or decrease target & hold for one second either to reset target to zero");
                panelsTelemetry.addLine("to change selected pid use dpad left / right");
                panelsTelemetry.addLine("to add a new pid add its input value to the switch statement in loop and increase maxPIDNum by 1");
                panelsTelemetry.addLine("to set increments press the button whose value you wish to change then use dpad up or down to change it by a factor of ten");
                panelsTelemetry.addLine("to turn off PID press share");
                panelsTelemetry.addLine("to remove text press options");
                panelsTelemetry.addLine("to continue press home button");
                panelsTelemetry.addLine("");
            }
            panelsTelemetry.addData("Selected Button", selectedButton);
            panelsTelemetry.addData("Cross Value", crossValue);
            panelsTelemetry.addData("Circle Value", circleValue);
            panelsTelemetry.addData("Square Value", squareValue);
            panelsTelemetry.addData("triangle Value", triangleValue);
        } else {
            switch (PIDNum){
                case 0:
                case 1: if(PIDActive) robotContainer.flywheel.targetVelocity = target; else robotContainer.flywheel.targetVelocity = 0;
                case 2: //robotContainer.turret.targetPositionDegrees = target;
                default:
            }

            if(robotContainer.driverController.share.wasJustPressed() || robotContainer.operatorController.share.wasJustPressed()){ PIDActive = !PIDActive;}

            if (robotContainer.driverController.dpadRight.wasJustPressed() || robotContainer.operatorController.dpadRight.wasJustPressed()){ PIDNum++; PIDNum %= maxPIDNum;}
            if (robotContainer.driverController.dpadLeft.wasJustPressed() || robotContainer.operatorController.dpadLeft.wasJustPressed()){ PIDNum--; PIDNum %= maxPIDNum;}

            if (robotContainer.driverController.dpadUp.wasJustPressed() || robotContainer.operatorController.dpadUp.wasJustPressed()){ target += increment; }
            if (robotContainer.driverController.dpadDown.wasJustPressed() || robotContainer.operatorController.dpadDown.wasJustPressed()){ target -= increment; }
            if (robotContainer.driverController.dpadDown.isHeldFor(1) || robotContainer.driverController.dpadUp.isHeldFor(1) || robotContainer.operatorController.dpadUp.isHeldFor(1) || robotContainer.operatorController.dpadDown.isHeldFor(1)) { target = 0; }

            if (robotContainer.driverController.cross.wasJustPressed() || robotContainer.operatorController.cross.wasJustPressed()){ increment = crossValue; }
            if (robotContainer.driverController.circle.wasJustPressed() || robotContainer.operatorController.circle.wasJustPressed()){ increment = circleValue; }
            if (robotContainer.driverController.square.wasJustPressed() || robotContainer.operatorController.square.wasJustPressed()){ increment = squareValue; }
            if (robotContainer.driverController.triangle.wasJustPressed() || robotContainer.operatorController.triangle.wasJustPressed()){ increment = triangleValue; }

            panelsTelemetry.addData("Target", target);
            panelsTelemetry.addData("Increment Value", increment);
            panelsTelemetry.addData("PID Number", PIDNum);
            panelsTelemetry.addLine("");
            panelsTelemetry.addData("Cross Value", crossValue);
            panelsTelemetry.addData("Circle Value", circleValue);
            panelsTelemetry.addData("Square Value", squareValue);
            panelsTelemetry.addData("triangle Value", triangleValue);
            panelsTelemetry.addLine("");
            panelsTelemetry.addData("Power", robotContainer.flywheel.flywheelPDF.lastTargetPower);
            panelsTelemetry.addData("P", robotContainer.flywheel.flywheelPDF.p);
            panelsTelemetry.addData("I", robotContainer.flywheel.flywheelPDF.i);
            panelsTelemetry.addData("D", robotContainer.flywheel.flywheelPDF.d);
            panelsTelemetry.addData("FF", robotContainer.flywheel.flywheelPDF.ff);
            panelsTelemetry.addData("PID", robotContainer.flywheel.flywheelPDF.pid);
            panelsTelemetry.addData("DT", robotContainer.flywheel.flywheelPDF.dt);
            panelsTelemetry.addData("Target Velocity", robotContainer.flywheel.flywheelPDF.target);
            panelsTelemetry.addData("Velocity", robotContainer.flywheel.flywheelPDF.velocity);
            panelsTelemetry.addData("Error", robotContainer.flywheel.flywheelPDF.error);
            panelsTelemetry.addData("error Diff", robotContainer.flywheel.flywheelPDF.errorDiff);
            panelsTelemetry.update();
        }

        panelsTelemetry.addLine("");
        panelsTelemetry.addData("Setup Mode", setup);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop(){
        robotContainer.stop();
    }
}
