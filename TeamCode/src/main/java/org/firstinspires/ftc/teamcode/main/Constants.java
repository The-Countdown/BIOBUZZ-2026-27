package org.firstinspires.ftc.teamcode.main;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

import java.util.HashMap;

/**
 * The `Constants` class provides a centralized location for all the fixed values and
 * Configurableurations used throughout the robot's code.
 */
public class Constants {

    @Configurable
    public static class Game {
        public enum ALLIANCE {
            BLUE,
            RED
        }

        public static Pose2D
            ORIGIN = new Pose2D(DistanceUnit.CM, 0, 0, AngleUnit.DEGREES, 0),
            CORNER_RESET_POSE = HelperFunctions.audienceOriginToPinpoint(new Pose2D(DistanceUnit.CM,162 / System.PINPOINT_Y_SCALER, -159 / System.PINPOINT_X_SCALER, AngleUnit.DEGREES, 180)),
            PROBOSCIS_RESET_POSE = HelperFunctions.audienceOriginToPinpoint(new Pose2D(DistanceUnit.CM,162 / System.PINPOINT_Y_SCALER, -149 / System.PINPOINT_X_SCALER, AngleUnit.DEGREES, 180)),
            FLOWER_RESET_POSE = HelperFunctions.audienceOriginToPinpoint(new Pose2D(DistanceUnit.CM,161.5 / System.PINPOINT_X_SCALER, 33 / System.PINPOINT_Y_SCALER, AngleUnit.DEGREES, 180));
        public static double
            GRAVITY = 9.811,
            GOAL_HEIGHT = 111.65,
            CELL_POSITION_X = 32.385, // (25.5 / 2) * 2.54
            CELL_POSITION_Y = 47.194660597; // cos(30 * (pi / 180)) * (42.91 / 2) * 2.54
    }

    @Configurable
    public static class Robot {
        public static int
            MOTOR_TICKS_PER_REVOLUTION = 28,
            MOTOR_UPDATE_TIME = 50,
            SERVO_UPDATE_TIME = 100,
            SERVO_POSITION_CHANGE_TIME = 250;
        public static double
            MOTOR_UPDATE_MIN_POWER_DIFF = 0.1,
            MOTOR_UPDATE_MIN_VELOCITY_DIFF = MOTOR_TICKS_PER_REVOLUTION * 10,
            SERVO_UPDATE_MIN_POWER_DIFF = 0.05,
            SERVO_UPDATE_MIN_POS_DIFF = 0.0125;

        public static final IMU.Parameters IMU_PARAMETERS = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                )
        );
    }

    @Configurable
    public static class System {
        public static final int
            LOOP_AVERAGE_WINDOW_SIZE = 30,
            TELEMETRY_UPDATE_INTERVAL_MS = 0,
            TELEMETRY_COMP_UPDATE_INTERVAL_MS = 750,
            PINPOINT_UPDATE_DELAY_MS = 50;
        public static final double
            PINPOINT_X_OFFSET_MM = 31,
            PINPOINT_Y_OFFSET_MM = -2.0,
            BETTER_IMU_PER_ROTATION_OFFSET = 3.1,
            PINPOINT_PER_ROTATION_OFFSET = 0.8,
            PINPOINT_X_SCALER = 1,
            PINPOINT_Y_SCALER = 1,
            AUTO_Y_SCALER = 1, //(123.0/81.0), // 1.5185185185185186
            AUTO_X_SCALER = 1; //(111.5/73.5); // 1.5170068027210883
        public enum OPMODE{
            TELEOP, AUTO, TUNER
        }
        public static final GoBildaPinpointDriver.GoBildaOdometryPods PINPOINT_ODOM_POD = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        public static final GoBildaPinpointDriver.EncoderDirection
            PINPOINT_X_ENCODER_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD,
            PINPOINT_Y_ENCODER_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;

    }

    @Configurable
    public static class Control {
        public static double
            JOYSTICK_SCALER_EXPONENT = 1.0,
            JOYSTICK_ROTATION_SCALER_EXPONENT = 1.0,
            MAX_DRIVE_ACCELERATION = 1,
            ROTATION_SCALER = 0.65;
    }

    @Configurable
    public static class LED {
        public static final HashMap<COLOR, LED_COLOR_VALUES> COLOR_MAP = new HashMap<COLOR, LED_COLOR_VALUES>() {{
            put(COLOR.OFF, new LED_COLOR_VALUES(500, 0.0));
            put(COLOR.RED, new LED_COLOR_VALUES(1100, 0.279));
            put(COLOR.ORANGE, new LED_COLOR_VALUES(1200, 0.333));
            put(COLOR.YELLOW, new LED_COLOR_VALUES(1300, 0.388));
            put(COLOR.SAGE, new LED_COLOR_VALUES(1400, 0.444));
            put(COLOR.GREEN, new LED_COLOR_VALUES(1500, 0.500));
            put(COLOR.AZURE, new LED_COLOR_VALUES(1600, 0.555));
            put(COLOR.BLUE, new LED_COLOR_VALUES(1700, 0.611));
            put(COLOR.INDIGO, new LED_COLOR_VALUES(1800, 0.666));
            put(COLOR.VIOLET, new LED_COLOR_VALUES(1900, 0.722));
            put(COLOR.WHITE, new LED_COLOR_VALUES(2500, 1.0));
        }};

        public enum COLOR {
            OFF,
            RED,
            ORANGE,
            YELLOW,
            SAGE,
            GREEN,
            AZURE,
            BLUE,
            INDIGO,
            VIOLET,
            WHITE
        }

        public static class LED_COLOR_VALUES {
            public final int MICROSECONDS; public final double ANALOG;
            public LED_COLOR_VALUES(int MICROSECONDS, double ANALOG) {
                this.MICROSECONDS = MICROSECONDS; this.ANALOG = ANALOG;
            }
        }

        public static double
            FLYWHEEL_GRADIANT_PERIOD = 100,
            RAINBOW_SPEED = 0.003;
    }

    @Configurable
    public static class Wings {
        public static double
            MAX = 0.41,
            EXTENDED = 0.4,
            MIN = 0.325,
            PARK = 0.41,
            FOLLOWER_OFFSET = 0.625;
        public static int DELAY_EXTENSION_MS = 250;
    }

    @Configurable
    public static class Proboscis {
        public static double
            DOWN = 0.825,
            UP = 0.25,
            HIT_FLOWER = 0.725;
    }

    @Configurable
    public static class Tongue {
        public static double
            UP = 0.15,
            DOWN = 0.575,
            HALFWAY = ((0.575 - 0.15) / 2) + 0.15,
            FOLLOWER_OFFSET = 0.075;
        public static int
            POSITION_CHANGE_MS = 250,
            TICK_NUMBER = 1;
    }

    @Configurable
    public static class Turret {
        public static double
            GEAR_RATIO = 64.0/3.0,
            DEGREES_PER_TICK = (360.0 / (GEAR_RATIO * Robot.MOTOR_TICKS_PER_REVOLUTION)), //135 / 224
            MAX_ANGLE = 180,
            MIN_ANGLE = -180,
            SPEED_FACTOR = 0.9,
            KP = 0.01,
            KI = 0.0,
            KD = 0.25,
            KF = 0.05,
            KVF = 17.5,
            TOLERANCE_DEGREES = 1.5,
            GEAR_SLOP = 0.5,
            TOLERANCE_TICKS = (TOLERANCE_DEGREES - GEAR_SLOP) / DEGREES_PER_TICK,
            GOAL_SHIFT_X = 0,
            GOAL_SHIFT_Y = 0,
            X_VELOCITY_MULTIPLIER = 0.75,
            Y_VELOCITY_MULTIPLIER = 0.75,
            GOAL_SHIFT_X_AMPLITUDE = 10,
            GOAL_SHIFT_Y_AMPLITUDE = 10,
            Y_THRESHOLD = 180,
            X_THRESHOLD = 180,
            ABSOLUTE_ENCODER_DEGREE_VARIANCE = 3.6 / 2.0,
            ABSOLUTE_ENCODER_OFFSET = -(ABSOLUTE_ENCODER_DEGREE_VARIANCE - 7.56);
        public static int
            ZERO_DEGREE_POSITION = 0,
            MAX_MOTOR = ZERO_DEGREE_POSITION + 300,
            MIN_MOTOR = ZERO_DEGREE_POSITION - 300;
        public static double[]
            HOOD_PRESETS = {0.58, 0.7, 0.95},
            HOOD_TABLE_DISTANCES = {50, 90, 130};

    }

    @Configurable
    public static class Hood {
        public static double[] POSITION_TABLE = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        public static double
            MIN_SERVO = 0,
            MAX_SERVO = 1;
    }

    @Configurable
    public static class Flywheel {
        public static double
            GEAR_RATIO = 3.0/4.0,
            KP = 0.08,
            KI = 0.0,
            KD = 0.0,
            KF = 1.08,
            KS = 0.2,
            KV = 1.175,
            KA = 0.0,
            HEIGHT = 0.0,
            DESIRED_MAX_HEIGHT = 0.0,
            POWER_VELOCITY_MULTIPLIER = 0;
        public static int
                MAX_VELOCITY = 2680,
                SPINUP_MS = 1500,
                SHOOT_MS = 350;
        public static double[]
            SPEED_TABLE = {0.90, 0.90, 0.91, 0.855, 0.865, 0.92, 0.95},
            SPEED_TABLE_DISTANCES = {90, 110, 120, 135, 150, 167, 220},
            KF_TABLE = {1.09, 1.088, 1.088, 1.06, 1.045, 1.04, 1.035, 1.036, 1.04, 1.04},
            KF_POWER_TABLE = {0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75};
    }

    @Configurable
    public static class Intake {
        public static double
            TOP_SPEED = 1,
            BEST_INTAKE_SPEED = 1,
            REVERSE_TOP_SPEED = 0.5;
    }

    @Configurable
    public static class PedroConstants {
        public static double
                primaryTranslationalForward = 0.3,
                secondaryTranslationalForward = 0.1,
                primaryTranslationalLateral = 0.260,
                secondaryTranslationalLateral = 0.075,
                threshold = 2.5,

                coast = 0.0085,
                brake = 0.0075,

                headingFeedback = 4.5,
                headingBrakeCoefficientsPrimary = 0.055,
                headingBrakeCoefficientsSecondary = 0.005,

                linearBrakeCoefficientsPrimary = 0.075,
                linearBrakeCoefficientsSecondary = 0.0495,
                quadraticBrakeCoefficientsPrimary = 0.001,
                quadraticBrakeCoefficientsSecondary  = 0.001,

                maxAchievableForwardVelocity = 100.0,
                maxAchievableStrafeVelocity = 85.0,
                naturalForwardDeceleration = 76.0,
                naturalStrafeDeceleration = 106.0,
                timeoutConstraint = 100.0;
    }
}
