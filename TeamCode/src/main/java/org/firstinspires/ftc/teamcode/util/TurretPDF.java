package org.firstinspires.ftc.teamcode.util;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.main.Status;

public class TurretPDF {
    public double error;
    public double lastError;
    public double p;
    public double i;
    public double ff;
    public double vff;
    public double d;
    public double pid;
    public double dt;
    public double errorDiff;
    public double current;
    public double target;
    public double lastTime;
    public double lastTargetPower;
    public TelemetryManager panelsTelemetry;

    public TurretPDF() {
        this.lastTargetPower = 0;
        this.lastTime = 0;
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    /**
     * Calculates the PDF output for the servo.
     * @return The calculated PDF output.
     */
    public double calculate(double targetPosition, double currentPosition, double headingVelocity) {
        current = currentPosition;
        target = targetPosition;

        if (Math.abs(target - currentPosition) < Constants.Turret.TOLERANCE_TICKS) {
            lastTargetPower = (Constants.Turret.KF / 2.0) * Math.signum(error);
//            if (Status.debugMode){ panelsTelemetry.addLine("Returned within tolerance"); panelsTelemetry.update(); }
            return lastTargetPower;
        }

        error = target - current;
        dt = System.currentTimeMillis() - lastTime;
        errorDiff = (error - lastError) / dt; // differance between the errors scaled by time

            p = Constants.Turret.KP * error; // proportional to error

            i += error * Constants.Turret.KI; // accounts for error over time

            d = Constants.Turret.KD * errorDiff; // this slows the acceleration down

            ff = Constants.Turret.KF * Math.signum(error); // flat addition to the power

            vff = Constants.Turret.KVF * ((headingVelocity / Constants.Turret.GEAR_RATIO) * (Constants.Robot.MOTOR_TICKS_PER_REVOLUTION / (2 * Math.PI)) / (100 * Constants.Robot.MOTOR_TICKS_PER_REVOLUTION)); // extra velocity in ticks per second for the motor


        pid = (p + i + d) + ff + vff;

        lastTargetPower = pid;

        lastTargetPower = HelperFunctions.clamp(lastTargetPower, -1, 1);

//         if (Status.debugMode){
//            panelsTelemetry.addData("Power", lastTargetPower);
//            panelsTelemetry.addData("P", p);
//            panelsTelemetry.addData("I", i);
//            panelsTelemetry.addData("D", d);
//            panelsTelemetry.addData("FF", ff);
//            panelsTelemetry.addData("PID", pid);
//            panelsTelemetry.addData("DT", dt);
//            panelsTelemetry.addData("Target Position", target);
//            panelsTelemetry.addData("Position", currentPosition);
//            panelsTelemetry.addData("Error", error);
//            panelsTelemetry.addData("error Diff", errorDiff);
//            panelsTelemetry.update();
//        }

        lastError = error;
        lastTime += dt;
        return lastTargetPower;
    }
}
