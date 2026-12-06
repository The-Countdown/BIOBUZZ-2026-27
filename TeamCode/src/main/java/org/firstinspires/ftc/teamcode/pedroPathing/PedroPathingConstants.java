package org.firstinspires.ftc.teamcode.pedroPathing;

import org.firstinspires.ftc.teamcode.main.Constants;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.main.Constants;

public class PedroPathingConstants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(Constants.System.PINPOINT_X_OFFSET_MM);
        c.yPodOffset.set(Constants.System.PINPOINT_Y_OFFSET_MM);
        c.xPodDirection.set(Constants.System.PINPOINT_X_ENCODER_DIRECTION);
        c.yPodDirection.set(Constants.System.PINPOINT_Y_ENCODER_DIRECTION);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(Constants.PedroConstants.primaryTranslationalForward);
                Controller secondaryTranslationalForward = Controller.proportional(Constants.PedroConstants.secondaryTranslationalForward);
                Controller primaryTranslationalLateral = Controller.proportional(Constants.PedroConstants.primaryTranslationalLateral);
                Controller secondaryTranslationalLateral = Controller.proportional(Constants.PedroConstants.secondaryTranslationalLateral);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(Constants.PedroConstants.threshold, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(Constants.PedroConstants.threshold, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(Constants.PedroConstants.coast));
                c.brake.set(Controller.proportionalFeedforward(Constants.PedroConstants.brake));

                c.headingFeedback.set(Controller.proportional(Constants.PedroConstants.headingFeedback));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(Constants.PedroConstants.headingBrakeCoefficientsPrimary, Constants.PedroConstants.headingBrakeCoefficientsSecondary));

                c.linearBrakeCoefficients.set(Matrix.diag(Constants.PedroConstants.linearBrakeCoefficientsPrimary, Constants.PedroConstants.linearBrakeCoefficientsSecondary));
                c.quadraticBrakeCoefficients.set(Matrix.diag(Constants.PedroConstants.quadraticBrakeCoefficientsPrimary, Constants.PedroConstants.quadraticBrakeCoefficientsSecondary));

                c.maxAchievableForwardVelocity.set(Constants.PedroConstants.maxAchievableForwardVelocity);
                c.maxAchievableStrafeVelocity.set(Constants.PedroConstants.maxAchievableStrafeVelocity);
                c.naturalForwardDeceleration.set(Constants.PedroConstants.naturalForwardDeceleration);
                c.naturalStrafeDeceleration.set(Constants.PedroConstants.naturalStrafeDeceleration);
                c.timeoutConstraint.set(Constants.PedroConstants.timeoutConstraint);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}