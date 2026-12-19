package org.firstinspires.ftc.teamcode.util;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;

public class FlywheelPDF {
    public double error;
    public double lastError;
    public double p;
    public double i;
    public double s;
    public double ff;
    public double d;
    public double pid;
    public double dt;
    public double errorDiff;
    public double velocity;
    public double target;
    public double lastTime;
    public double lastTargetPower;
    public TelemetryManager panelsTelemetry;

    public FlywheelPDF() {
        this.lastTargetPower = 0;
        this.lastTime = 0;
        this.velocity = 0;
        this.target = 0;
        this.i = 0;
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

            /**
             * Calculates the PDF output for the Flywheel Motor.
             * @return The calculated PDF output.
             */
            public double calculate(double targetVelocity) {
                target = targetVelocity;
                if (target < 100) {
                    return 0;
                }

                velocity = RobotContainer.HardwareDevices.flywheelMotorLeader.getVelocity();

                if (velocity > 4000) { velocity =  RobotContainer.HardwareDevices.flywheelMotorFollower.getVelocity();}
                if (velocity > 4000) { return targetVelocity / Constants.Flywheel.MAX_VELOCITY;}

                if (velocity < 100 && lastTargetPower > 0.1 && lastTime > 500) { velocity =  RobotContainer.HardwareDevices.flywheelMotorFollower.getVelocity();}

                error = target - velocity;
                dt = System.currentTimeMillis() - lastTime;
                errorDiff = (error - lastError) / dt; // differance between the errors scaled by time

                p = Constants.Flywheel.KP * error; // proportional to error

                i += error * Constants.Flywheel.KI; // accounts for error over time

                d = Constants.Flywheel.KD * errorDiff; // this slows the acceleration down

                ff = (HelperFunctions.tableInterpolate(Constants.Flywheel.KF_POWER_TABLE, Constants.Flywheel.KF_TABLE, velocity / Constants.Flywheel.MAX_VELOCITY) * target) / Constants.Flywheel.MAX_VELOCITY; // 1. flat addition to the power


                pid = (s + p + i + d) + ff;

                lastTargetPower = HelperFunctions.clamp(pid, 0, 1);

                if (Status.debugMode){
                    panelsTelemetry.addData("Power", lastTargetPower);
                    panelsTelemetry.addData("P", p);
                    panelsTelemetry.addData("I", i);
                    panelsTelemetry.addData("D", d);
                    panelsTelemetry.addData("FF", ff);
                    panelsTelemetry.addData("PID", pid);
                    panelsTelemetry.addData("DT", dt);
                    panelsTelemetry.addData("Target Velocity", target);
                    panelsTelemetry.addData("Velocity", velocity);
                    panelsTelemetry.addData("Error", error);
                    panelsTelemetry.addData("error Diff", errorDiff);
                    panelsTelemetry.addData("dist to goal", HelperFunctions.disToGoal());
                    panelsTelemetry.update();
                }

                lastError = error;
                lastTime += dt;
                return lastTargetPower;
            }
        }
