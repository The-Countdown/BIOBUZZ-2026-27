package org.firstinspires.ftc.teamcode.main;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.hardware.BetterCRServo;
import org.firstinspires.ftc.teamcode.hardware.BetterDcMotor;
import org.firstinspires.ftc.teamcode.hardware.BetterServo;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Wall;
import org.firstinspires.ftc.teamcode.util.PositionProvider;
import org.firstinspires.ftc.teamcode.subsystems.Proboscis;
import org.firstinspires.ftc.teamcode.subsystems.IndicatorLighting;
import org.firstinspires.ftc.teamcode.threadedPrograms.LocalizationUpdater;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Tongue;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Wings;
import org.firstinspires.ftc.teamcode.util.DelayedActionManager;
import org.firstinspires.ftc.teamcode.hardware.GamepadWrapper;
import org.firstinspires.ftc.teamcode.hardware.LinkedMotors;
import org.firstinspires.ftc.teamcode.hardware.LinkedServos;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;
import org.firstinspires.ftc.teamcode.threadedPrograms.TelemetryLogger;

import java.io.File;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;

/**
 * The Robot class serves as the central manager for all robot hardware and high-level operations.
 * It initializes and provides access to key components such as the IMU, Limelight, swerve drive modules,
 * and associated control mechanisms. This class also manages the interaction with the FTC SDK, handles
 * asynchronous tasks through a Handler, and provides utility methods for common robot operations.
 * The {@link HardwareDevices} nested class contains static members that describe the different types of hardware the robot uses.
 * This class acts as the main interface for controlling the robot, offering a structured and organized
 * approach to managing complex robotic systems.
 */
public class RobotContainer {
    public double startTimeMs = System.currentTimeMillis();
    public OpMode opMode;
    public HardwareMap hardwareMap;
    public Telemetry telemetry;
    public TelemetryManager panelsTelemetry;
    public boolean isRunning = false;
    public final Map<String, LinkedList<Double>> loopTimesMap = new HashMap<>();
    public final Map<String, ElapsedTime> loopTimers = new HashMap<>();
    private final ElapsedTime telemetryLoopTimer = new ElapsedTime();
    private final ArrayList<String> eventTelemetry = new ArrayList<>();
    private final ArrayList<String> eventTelemetryCaptions = new ArrayList<>();
    private final ArrayList<Object> eventTelemetryValues = new ArrayList<>();
    private Map<String, Object> currentLoopData = new HashMap<>();
    public TelemetryLogger telemetryLogger;
    public LocalizationUpdater localizationUpdater;
    public DelayedActionManager delayedActionManager = new DelayedActionManager(this);
    public PositionProvider positionProvider;
    public IndicatorLighting.Light indicatorLights;
    public IndicatorLighting.Group allIndicatorLights;
//    public static BNO055IMU.Parameters betterIMUP = new BNO055IMU.Parameters();
    public GamepadWrapper driverController;
    public GamepadWrapper operatorController;
    public Drivetrain drivetrain;
    public Turret turret;
    public Hood hood;
    public Flywheel flywheel;
    public Intake intake;
    public Tongue tongue;
    public Wings wings;
    public Wall wall;
    public LimeLight limeLight;
    public Proboscis proboscis;
    public double controlHubVoltage;
    public double expansionHubVoltage;
    public double controlHubCurrent;
    public double expansionHubCurrent;
    public double switchCurrent;
    public ArrayList<String> telemetryHeaderList;
    public Map<String, ArrayList<String>> telemetryCache;
    public double CURRENT_LOOP_TIME_MS;
    public double PREV_LOOP_TIME_MS;
    public static class HardwareDevices {
        public static List<LynxModule> allHubs;
        public static LynxModule controlHub;
        public static LynxModule expansionHub;
        public static IMU imu;
//        public static BetterIMU betterIMU;

        public static GoBildaPinpointDriver pinpoint;
        public static AnalogInput switchCurrentSensor;
        public static AnalogInput absoluteEncoder;
        public static AnalogInput wallServoLeaderAnalog;
        public static AnalogInput wallServoFollowerAnalog;

        public static BetterDcMotor leftFront;
        public static BetterDcMotor rightFront;
        public static BetterDcMotor leftBack;
        public static BetterDcMotor rightBack;

        // Gobuilda RGB indicator light
        public static ServoImplEx indicatorLights;

        // Turret
        public static BetterDcMotor flywheelMotorLeader;
        public static BetterDcMotor flywheelMotorFollower;
        public static BetterDcMotor turretMotor;
        public static BetterServo hoodServo;
        public static BetterServo tongueServoLeader;
        public static BetterServo tongueServoFollower;
        public static BetterServo proboscisServo;

        // Intake
        public static BetterDcMotor intakeMotor;

        // Wings
        public static BetterServo wingsServoLeader;
        public static BetterServo wingsServoFollower;
        public static Limelight3A limeLight;
        public static BetterCRServo wallServoLeader;
        public static BetterCRServo wallServoFollower;

    }

    public RobotContainer(OpMode opMode) throws InterruptedException {
        this.opMode = opMode;
        this.hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;
        this.telemetryCache = new HashMap<>();
        this.telemetryHeaderList = new ArrayList<>();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        HardwareDevices.indicatorLights = getHardwareDevice(ServoImplEx.class, "indicatorLights");
        indicatorLights = new IndicatorLighting.Light(this, HardwareDevices.indicatorLights);
        allIndicatorLights = new IndicatorLighting.Group(this);
        allIndicatorLights.addLight(indicatorLights);

        allIndicatorLights.setColor(Constants.LED.COLOR.RED);

        HardwareDevices.imu = getHardwareDevice(IMU.class, "imu");
        HardwareDevices.imu.initialize(Constants.Robot.IMU_PARAMETERS);

//        HardwareDevices.betterIMU = new BetterIMU(getHardwareDevice(AdafruitBNO055IMU.class, "betterIMU"));
//        betterIMUP.mode = BNO055IMU.SensorMode.IMU;
//        betterIMUP.angleUnit = BNO055IMU.AngleUnit.DEGREES;
//        betterIMUP.accelUnit = BNO055IMU.AccelUnit.METERS_PERSEC_PERSEC;
//        betterIMUP.calibrationDataFile = "AdafruitIMUCalibration.json";
//
//        HardwareDevices.betterIMU.initialize(betterIMUP);
        panelsTelemetry.addLine("Calibrating External IMU...");
        panelsTelemetry.update(telemetry);
        Thread.sleep(800); // Ensure that the IMU has some still time so that it will auto calibrate at zero.

        HardwareDevices.pinpoint = getHardwareDevice(GoBildaPinpointDriver.class, "pinpoint");
        HardwareDevices.pinpoint.setOffsets(Constants.System.PINPOINT_X_OFFSET_MM, Constants.System.PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        HardwareDevices.pinpoint.setEncoderResolution(Constants.System.PINPOINT_ODOM_POD);
        HardwareDevices.pinpoint.setEncoderDirections(Constants.System.PINPOINT_X_ENCODER_DIRECTION, Constants.System.PINPOINT_Y_ENCODER_DIRECTION);

        HardwareDevices.switchCurrentSensor = getHardwareDevice(AnalogInput.class, "switchCurrentSensor");
        HardwareDevices.absoluteEncoder = getHardwareDevice(AnalogInput.class, "absoluteEncoder");
        HardwareDevices.wallServoLeaderAnalog = getHardwareDevice(AnalogInput.class, "wallServoLeaderAnalog");
        HardwareDevices.wallServoFollowerAnalog = getHardwareDevice(AnalogInput.class, "wallServoFollowerAnalog");

        HardwareDevices.leftFront = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "leftFront"), Constants.Robot.MOTOR_UPDATE_TIME, Constants.Robot.MOTOR_UPDATE_MIN_POWER_DIFF, Constants.Robot.MOTOR_UPDATE_MIN_VELOCITY_DIFF);
        HardwareDevices.rightFront = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "rightFront"), Constants.Robot.MOTOR_UPDATE_TIME, Constants.Robot.MOTOR_UPDATE_MIN_POWER_DIFF, Constants.Robot.MOTOR_UPDATE_MIN_VELOCITY_DIFF);
        HardwareDevices.leftBack = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "leftBack"), Constants.Robot.MOTOR_UPDATE_TIME, Constants.Robot.MOTOR_UPDATE_MIN_POWER_DIFF, Constants.Robot.MOTOR_UPDATE_MIN_VELOCITY_DIFF);
        HardwareDevices.rightBack = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "rightBack"), Constants.Robot.MOTOR_UPDATE_TIME, Constants.Robot.MOTOR_UPDATE_MIN_POWER_DIFF, Constants.Robot.MOTOR_UPDATE_MIN_VELOCITY_DIFF);

        HardwareDevices.leftFront.setDirection(DcMotorImplEx.Direction.REVERSE);
        HardwareDevices.rightFront.setDirection(DcMotorImplEx.Direction.FORWARD);
        HardwareDevices.leftBack.setDirection(DcMotorImplEx.Direction.REVERSE);
        HardwareDevices.rightBack.setDirection(DcMotorImplEx.Direction.FORWARD);

        HardwareDevices.leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        HardwareDevices.rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        HardwareDevices.leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        HardwareDevices.rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        HardwareDevices.hoodServo = new BetterServo(getHardwareDevice(ServoImplEx.class, "hoodServo"), Constants.Robot.SERVO_UPDATE_TIME, 0);
        HardwareDevices.turretMotor = new BetterDcMotor(getHardwareDevice(DcMotorImplEx.class, "turretMotor"), 0, 0, 0);

        HardwareDevices.intakeMotor = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "intakeMotor"), Constants.Robot.MOTOR_UPDATE_TIME, Constants.Robot.MOTOR_UPDATE_MIN_POWER_DIFF, Constants.Robot.MOTOR_UPDATE_MIN_VELOCITY_DIFF);

        HardwareDevices.flywheelMotorLeader = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "flywheelMotorLeader"), 0, 0, 0);
        HardwareDevices.flywheelMotorFollower = new BetterDcMotor(hardwareMap.get(DcMotorImplEx.class, "flywheelMotorFollower"), 0, 0, 0);

        HardwareDevices.wingsServoLeader = new BetterServo(getHardwareDevice(ServoImplEx.class, "wingsServoLeader"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POS_DIFF);
        HardwareDevices.wingsServoFollower = new BetterServo(getHardwareDevice(ServoImplEx.class, "wingsServoFollower"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POS_DIFF);
        LinkedServos wingsServos = new LinkedServos(HardwareDevices.wingsServoLeader, HardwareDevices.wingsServoFollower);

        HardwareDevices.wallServoLeader = new BetterCRServo(getHardwareDevice(CRServoImplEx.class, "wallServoLeader"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POWER_DIFF);
        HardwareDevices.wallServoFollower = new BetterCRServo(getHardwareDevice(CRServoImplEx.class, "wallServoFollower"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POWER_DIFF);
        LinkedServos wallServos = new LinkedServos(HardwareDevices.wallServoLeader, HardwareDevices.wallServoFollower);

        HardwareDevices.tongueServoLeader = new BetterServo(getHardwareDevice(ServoImplEx.class, "tongueServoLeader"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POS_DIFF);
        HardwareDevices.tongueServoFollower = new BetterServo(getHardwareDevice(ServoImplEx.class, "tongueServoFollower"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POS_DIFF);

        HardwareDevices.proboscisServo = new BetterServo(getHardwareDevice(ServoImplEx.class, "proboscisServo"), Constants.Robot.SERVO_UPDATE_TIME, Constants.Robot.SERVO_UPDATE_MIN_POS_DIFF);

        HardwareDevices.limeLight = hardwareMap.get(Limelight3A.class, "limeLight");

        LinkedMotors flywheelMotors = new LinkedMotors(HardwareDevices.flywheelMotorLeader, HardwareDevices.flywheelMotorFollower);
        LinkedServos tongueServos = new LinkedServos(HardwareDevices.tongueServoLeader, HardwareDevices.tongueServoFollower);
        HardwareDevices.flywheelMotorLeader.setDirection(DcMotorImplEx.Direction.REVERSE);
        HardwareDevices.flywheelMotorLeader.setDirection(DcMotorImplEx.Direction.REVERSE);
        HardwareDevices.wallServoFollower.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelMotors.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotors.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        HardwareDevices.turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        positionProvider = new PositionProvider();

        turret = new Turret(this, HardwareDevices.turretMotor);
        hood = new Hood(this, HardwareDevices.hoodServo);
        flywheel = new Flywheel(this, flywheelMotors);
        intake = new Intake(this, HardwareDevices.intakeMotor);
        tongue = new Tongue(this, tongueServos);
        wings = new Wings(this, wingsServos);
        wall = new Wall(this, wallServos);
        proboscis = new Proboscis(this, HardwareDevices.proboscisServo);
        limeLight = new LimeLight(this, HardwareDevices.limeLight);
        drivetrain = new Drivetrain(this, HardwareDevices.leftFront, HardwareDevices.rightFront, HardwareDevices.leftBack, HardwareDevices.rightBack);

        registerLoopTimer("teleOp");
        registerLoopTimer("pinpointUpdater");
        registerLoopTimer("telemetryLogger");
    }

    public void init() {
        this.isRunning = true;
        RobotContainer.HardwareDevices.imu.resetYaw();
        HardwareDevices.allHubs = hardwareMap.getAll(LynxModule.class);
        HardwareDevices.controlHub = hardwareMap.get(LynxModule.class, "Control Hub");
        HardwareDevices.expansionHub = hardwareMap.get(LynxModule.class, "Expansion Hub 2");
        HardwareDevices.pinpoint.recalibrateIMU();
        HardwareDevices.pinpoint.resetPosAndIMU();
        HardwareDevices.limeLight.resetDeviceConfigurationForOpMode();
        for (LynxModule hub : HardwareDevices.allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Reset the IMU angle
//        HardwareDevices.betterIMU.resetAngle();

        if (Status.competitionMode) {
            telemetry.setMsTransmissionInterval(Constants.System.TELEMETRY_COMP_UPDATE_INTERVAL_MS);
            Status.loggingToFile = false;
        } else {
            telemetry.setMsTransmissionInterval(Constants.System.TELEMETRY_UPDATE_INTERVAL_MS);
        }

        panelsTelemetry.debug("Calibrating Pinpoint...");
        panelsTelemetry.update(telemetry);

        try {
            Thread.sleep(500);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }

        HardwareDevices.limeLight.start();

        panelsTelemetry.debug("Starting Limelight...");
        panelsTelemetry.update(telemetry);

        try {
            Thread.sleep(250);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }

        limeLight.updatePipeline();


        panelsTelemetry.debug("Setting Limelight Pipeline...");
        panelsTelemetry.update(telemetry);

        try {
            Thread.sleep(250);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
    }

    public void initLoop() {
        panelsTelemetry.debug("Status: Initialized");
        panelsTelemetry.debug("Alliance: " + Status.alliance.toString());
        panelsTelemetry.update(telemetry);
        allIndicatorLights.rainbow();
    }

    public void start(OpMode opmode, boolean teleop) {

        Status.goalPose = Constants.Game.ORIGIN;

        driverController = new GamepadWrapper(opmode.gamepad1);
        operatorController = new GamepadWrapper(opmode.gamepad2);
        Status.isDrivingActive = false;

        // Start the required threads
        telemetryLogger = new TelemetryLogger(this);
        telemetryLogger.start();
        localizationUpdater = new LocalizationUpdater(this, teleop);
        localizationUpdater.start();
    }

    public void stop() {
        Status.opModeIsActive = false;
        if (Status.loggingToFile){
            writeDataLog();
            writeEventLog();
        }

        if (this.localizationUpdater != null) {
            this.localizationUpdater.stopThread();
            try {
                this.localizationUpdater.join();
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

        if (this.telemetryLogger != null) {
            this.telemetryLogger.stopThread();
            try {
                this.telemetryLogger.join();
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }
    }

    public void update(Constants.System.OPMODE opmode) {
        CURRENT_LOOP_TIME_MS = updateLoopTime("teleOp");
        refreshData();

        // Voltage & Current for subsystems
//        switchCurrent = (HardwareDevices.switchCurrentSensor.getVoltage() / 3.3) * 80;
        controlHubVoltage = HardwareDevices.controlHub.getInputVoltage(VoltageUnit.VOLTS);


        delayedActionManager.update();
        allIndicatorLights.lightsUpdate();
        limeLight.update();

        if (opmode == Constants.System.OPMODE.TELEOP || opmode == Constants.System.OPMODE.TUNER){
            driverController.update();
            operatorController.update();
            drivetrain.driveJoystickUpdate();
            drivetrain.update();
            positionProvider.update();

            tongue.update();
            proboscis.update();
            wings.update();
            wall.update();
            intake.update();
        }

        if (opmode == Constants.System.OPMODE.AUTO) {
            positionProvider.updateGoalPose();
        }

        // Subsystems with PIDs will need both of these booleans
            turret.update(opmode == Constants.System.OPMODE.TELEOP, opmode == Constants.System.OPMODE.TUNER);
            hood.update();
            flywheel.update(opmode == Constants.System.OPMODE.TELEOP, opmode == Constants.System.OPMODE.TUNER);

        PREV_LOOP_TIME_MS = CURRENT_LOOP_TIME_MS;
    }

    /**
     * Add or update a retained line of telemetry.
     */
    public void addEventTelemetry(String caption, Object value) { // This is useful in error detection / major failure point location
        eventTelemetryCaptions.add(caption);
        eventTelemetryValues.add(value);
        eventTelemetry.add("TIME OF EVENT" + ": " + (System.currentTimeMillis() - startTimeMs)+ "\n" + caption + ": " + value.toString());
    }

    public void displayEventTelemetry() {
        for (int i = 0; i < eventTelemetryCaptions.size(); i++) {
            panelsTelemetry.addData(eventTelemetryCaptions.get(i), eventTelemetryValues.get(i));
        }
    }

    public void writeToFile (String fileName, String data) {
        File myFileName = AppUtil.getInstance().getSettingsFile(fileName);
        ReadWriteFile.writeFile(myFileName, data);
    }

    public void addCaptionLine(String caption){
        panelsTelemetry.addLine(caption);
    }

    public void addBlankLine(){
        panelsTelemetry.addLine("");
    }

    public void addDataLog(String caption, Object data, boolean driveStation) {
        if (driveStation) {
            panelsTelemetry.addData(caption, data);
        }

        if (Status.loggingToFile) {
            if (data == null) data = "null";

            String dataString = data.toString();

            dataString = dataString.replaceAll(",", "|");


            // Add new headers if needed
            if (!telemetryHeaderList.contains(caption)) {
                telemetryHeaderList.add(caption);
                telemetryCache.put(caption, new ArrayList<>());
            }

            // Put this loop’s value in the buffer
            currentLoopData.put(caption, dataString);
        }
    }

    public void commitLoopData() {
        if (Status.loggingToFile) {
            // Determine the current row number
            int row = telemetryCache.get(telemetryHeaderList.get(0)).size();

            // For every column, add value from buffer or empty string
            for (String header : telemetryHeaderList) {
                ArrayList<String> column = telemetryCache.get(header);
                String value = currentLoopData.getOrDefault(header, "").toString();
                column.add(value);
            }

            // Clear the buffer for the next loop
            currentLoopData.clear();
        }
    }

    public void writeDataLog() {
        StringBuilder csvLog = new StringBuilder();

        for (int i = 0; i < telemetryHeaderList.size(); i++) {
            csvLog.append(telemetryHeaderList.get(i));
            if (i < telemetryHeaderList.size() - 1) csvLog.append(',');
        }
        csvLog.append('\n');

        int rowCount = 0;
        if (!telemetryHeaderList.isEmpty()) {
            rowCount = telemetryCache.get(telemetryHeaderList.get(0)).size();
        }

        for (int row = 0; row < rowCount; row++) {
            for (int col = 0; col < telemetryHeaderList.size(); col++) {
                String header = telemetryHeaderList.get(col);
                ArrayList<String> columnData = telemetryCache.get(header);
                csvLog.append(columnData.get(row));
                if (col < telemetryHeaderList.size() - 1) csvLog.append(',');
            }
            csvLog.append('\n');
        }

        writeToFile("TelemetryLog.txt", csvLog.toString());
    }

    public void writeEventLog() {
        StringBuilder log = new StringBuilder();

        for (int i = 0; i < eventTelemetry.size(); i++) {
            log.append(eventTelemetry.get(i));
            log.append('\n');
            log.append('\n');
        }

        writeToFile("EventLog.txt", log.toString());
    }


    /**
     * Retrieves a hardware device from the hardware map.
     * <p>
     * This method attempts to retrieve a specific hardware device from the hardware map,
     * based on the provided class type and device name. If the device is found, it is
     * returned; otherwise, an error message is added to the telemetry, and null is returned.
     *
     * @param <T>           The type of the hardware device being requested.
     * @param hardwareClass The class of the hardware device (e.g., DcMotor.class, Servo.class).
     * @param name          The name of the hardware device as configured in the Robot Controller app.
     * @return The requested hardware device if found; null otherwise.
     */
    public <T> T getHardwareDevice(Class<T> hardwareClass, String name) {
        try {
            return hardwareMap.get(hardwareClass, name);
        } catch (Exception e) {
            telemetry.addLine("Could not load hardware class: '" + name + "' and got error: '" + e + "'");
            return null; // Or throw the exception if you prefer
        }
    }

    /** This is for hardware error that are critical and code execution should stop to tell the user of the error. */
    public void testCriticalHardwareDevice(Object hardwareClass) {
        if (hardwareClass == null) {
            telemetry.log().clear();
            telemetry.addLine("Failed to load hardware class, class is null");
            telemetry.addLine("This message will show for 10 seconds.");
            telemetry.update();
            try {
                Thread.sleep(10000); // 10 seconds = 10000 milliseconds.
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt(); // Do something here, prob something else.
            }
        }
    }

    /**
     * Refreshes the data from all Lynx Modules (hubs) by clearing their bulk data cache.
     * <p>
     * This method is crucial for ensuring that the robot is operating with the most up-to-date
     * sensor and motor data. The Lynx Modules use a bulk data cache to optimize data transfer.
     * However, if data in this cache becomes stale, the robot's actions might be based on
     * outdated information.
     * <p>
     * This method should be called periodically or whenever you suspect that the data in the
     * bulk cache might be outdated. Common scenarios include:
     * - At the start of a new control loop iteration in teleop or autonomous.
     * - After a significant delay or pause in the robot's operation.
     * - Before reading critical sensor values that need to be absolutely current.
     * - If there is a change in the bulk caching mode.
     * <p>
     * Calling this method ensures that the next time you read data from the hubs, the latest
     * information will be fetched, rather than possibly outdated cached data.
     */
    public void refreshData() {
        for (LynxModule hub : HardwareDevices.allHubs) {
            hub.clearBulkCache();
        }
    }

    public synchronized void registerLoopTimer(String name) {
        loopTimesMap.put(name, new LinkedList<>());
        loopTimers.put(name, new ElapsedTime());
    }

    /**
     * Call at the top of your named loop.
     * @return The elapsed time (ms) since last call for this name.
     */
    public synchronized double updateLoopTime(String name) {
        ElapsedTime timer = loopTimers.get(name);
        LinkedList<Double> times = loopTimesMap.get(name);
        if (timer == null || times == null) {
            throw new IllegalArgumentException("LoopTimer not registered: " + name);
        }
        double dt = timer.milliseconds();
        timer.reset();
        times.add(dt);
        if (times.size() > Constants.System.LOOP_AVERAGE_WINDOW_SIZE) {
            times.removeFirst();
        }
        return dt;
    }

    /** Call anywhere to get the rolling average for that loop name. */
    public synchronized double getRollingAverageLoopTime(String name) {
        LinkedList<Double> times = loopTimesMap.get(name);
        if (times == null || times.isEmpty()) return 0;
        double sum = 0;
        for (double t : times) sum += t;
        return sum / times.size();
    }

    public synchronized double getLoopTime(String name) {
        LinkedList<Double> times = loopTimesMap.get(name);
        if (times == null || times.isEmpty()) return 0;
        return times.getLast();
    }

    public void updateTelemetry() {
        if (telemetryLoopTimer.milliseconds() < Constants.System.TELEMETRY_UPDATE_INTERVAL_MS && !Status.competitionMode) {
            return;
        } else if (telemetryLoopTimer.milliseconds() < Constants.System.TELEMETRY_COMP_UPDATE_INTERVAL_MS && Status.competitionMode) {
            return;
        }
        telemetryLoopTimer.reset();
        // This line is required for the logViewer to work correctly
        // It also need to be at column zero and spelled exactly "Time Stamp"
            addDataLog("Time Stamp", System.currentTimeMillis() - startTimeMs, true);
        addBlankLine();

        addCaptionLine("Loop Times");
            addDataLog("OpMode Avg Loop Time", (int) getRollingAverageLoopTime("teleOp") + " ms", true);
            addDataLog("OpMode Loop Time", (int) CURRENT_LOOP_TIME_MS + " ms", true);
//            addDataLog("Pinpoint Avg Loop Time", (int) localizationUpdater.CURRENT_LOOP_TIME_AVG_MS + " ms", false);
        addBlankLine();

        addCaptionLine("Testing : Flywheel Velocity");
            addDataLog("distDiff / dt", (flywheel.distDiff / flywheel.dt), true);
        addBlankLine();

//        addCaptionLine("Testing : Absolute Encoder");
//            addDataLog("Turret ticks", turret.currentPosition, true);
//            addDataLog("Absolute Degrees", turret.absolutePositionDegrees(), true);
//            addDataLog("Degrees", turret.motorToAngle(turret.currentPosition), true);
//            addDataLog("Preposed Offset", Status.turretZeroOffset + turret.errorTicks - Math.min(((turret.angleToMotor(Math.signum(turret.errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE * turret.errorTicks)) / 10), Math.signum(turret.errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE), true);
//            addDataLog("Abs Offset", turret.errorTicks - Math.min(((turret.angleToMotor(Math.signum(turret.errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE * turret.errorTicks)) / 10), Math.signum(turret.errorTicks) * Constants.Turret.ABSOLUTE_ENCODER_DEGREE_VARIANCE), true);
//            addDataLog("Error Ticks", turret.errorTicks, true);
//            addDataLog("Turret Offset", Status.turretZeroOffset, true);
//            addDataLog("Error degrees", turret.absolutePositionDegrees() - turret.motorToAngle(turret.currentPosition), true);
//        addBlankLine();

        addCaptionLine("Testing : limeLight");
            addDataLog("Turret ticks", turret.currentPosition, true);
            addDataLog("Preposed Offset diff", limeLight.hiveTrackingOffset(), true);
            addDataLog("Total TX Degrees", turret.angleToMotor(limeLight.hiveTrackingOffset()), true);
            addDataLog("Degrees", turret.motorToAngle(turret.currentPosition), true);
            addDataLog("Hive Tipped", limeLight.hiveTipped(), true);
            if (limeLight.hasResult()){
                addDataLog("results list", limeLight.result.getFiducialResults().size(), true);
                addDataLog("results empty", limeLight.result.getFiducialResults().isEmpty(), true);
            } else {
                addDataLog("results list", "No Result", true);
                addDataLog("results empty", "No Result", true);
            }
            addDataLog("Valid result", limeLight.hasResult(), true);
            addDataLog("Pipeline In Use", limeLight.pipelineInUse, true);
        addBlankLine();

        if (Status.debugMode) { // Stuff in competition mode.

            addCaptionLine("Match Info");
                addDataLog("Alliance", Status.alliance, true);
                addDataLog("Competition Mode: ", Status.competitionMode, false);
                addDataLog("Logging to File: ", Status.loggingToFile, false);
            addBlankLine();

            addCaptionLine("Current Pull");
                addDataLog("Switch Amps", switchCurrent + " A", true);
            addBlankLine();

            addCaptionLine("Robot Pose");
                addDataLog("Pinpoint X", Status.currentX + " cm", true);
                addDataLog("Pinpoint Y", Status.currentY + " cm", true);
                addDataLog("Robot Heading", Status.currentHeading, true);
            addBlankLine();

        } else if (!Status.competitionMode){ // Stuff not in competition mode.

            // Get current and voltage for telemetry
                expansionHubVoltage = HardwareDevices.expansionHub.getInputVoltage(VoltageUnit.VOLTS);
                controlHubCurrent = HardwareDevices.controlHub.getCurrent(CurrentUnit.AMPS);
                expansionHubCurrent = HardwareDevices.expansionHub.getCurrent(CurrentUnit.AMPS);

            addCaptionLine("Voltages and Currents MAIN");
                addDataLog("Control Hub Voltage", controlHubVoltage + " V", false);
                addDataLog("Expansion Hub Voltage", expansionHubVoltage + " V", false);
                addDataLog("Control Hub Current", controlHubCurrent + " A", true);
                addDataLog("Expansion Hub Current", expansionHubCurrent + " A", true);
                addDataLog("Switch Amps", switchCurrent + " A", false);
            addBlankLine();

            addCaptionLine("Loop Times");
                addDataLog("OpMode Loop Time", (int) CURRENT_LOOP_TIME_MS + " ms", true);
                addDataLog("Pinpoint Loop Time", (int) localizationUpdater.CURRENT_LOOP_TIME_MS + " ms", false);
                addDataLog("OpMode Avg Loop Time", (int) getRollingAverageLoopTime("teleOp") + " ms", true);
                addDataLog("Pinpoint Avg Loop Time", (int) localizationUpdater.CURRENT_LOOP_TIME_AVG_MS + " ms", false);
            addBlankLine();

            addCaptionLine("Position & Heading");
                addDataLog("Robot Heading", Status.currentHeading, true);
                addDataLog("Robot Position", Status.currentPose, false);
                addDataLog("Robot X", Status.currentX + " cm", true);
                addDataLog("Robot Y", Status.currentY + " cm", true);
//                addDataLog("Use Better IMU", Constants.System.USE_BETTER_IMU, false);
                addDataLog("Pinpoint Status", RobotContainer.HardwareDevices.pinpoint.getDeviceStatus(), false);
                addDataLog("Pinpoint Heading", RobotContainer.HardwareDevices.pinpoint.getPosition().getHeading(AngleUnit.DEGREES), false);
//                addDataLog("Better IMU Heading", HardwareDevices.betterIMU.getAngle(), false);
            addBlankLine();

            addCaptionLine("General Info");
                addDataLog("Field Oriented", Status.fieldOriented, true);
                addDataLog("Goal Position", Status.goalPose, true);
                addDataLog("Distance to Goal", HelperFunctions.disToGoal(), true);
            addBlankLine();

            addCaptionLine("Drivetrain");
                addDataLog("Drivetrain Y Target", drivetrain.driveTargets[0], false);
                addDataLog("Drivetrain Y Output", drivetrain.driveOutputs[0], false);
                addDataLog("Drivetrain X Target", drivetrain.driveTargets[1], false);
                addDataLog("Drivetrain X Output", drivetrain.driveOutputs[1], false);
            addBlankLine();

            addCaptionLine("Flywheel");
                addDataLog("Flywheel Target Velocity", flywheel.targetVelocity, true);
                addDataLog("Flywheel Current Velocity", flywheel.getFlywheelVelocity(), true);
                addDataLog("Flywheel Error", flywheel.error, true);
                addDataLog("Flywheel Toggle", Status.flywheelToggle, true);
                addDataLog("Flywheel Leader Current Velocity", HardwareDevices.flywheelMotorLeader.getVelocity(), false);
                addDataLog("Flywheel Follower Current Velocity", HardwareDevices.flywheelMotorFollower.getVelocity(), false);
            addBlankLine();

            addCaptionLine("Turret & Hood");
                addDataLog("Turret Target Position", turret.getTargetPosition(), true);
                addDataLog("Turret Target Position Degrees", turret.getTargetPositionDegrees(), false);
                addDataLog("Turret Current Angle", turret.getPositionDegrees(), false);
                addDataLog("Turret Motor Position", turret.getPosition(), true);
                addDataLog("Turret PID Output", turret.turretPDFOutput, false);
                addDataLog("Hood Position", HardwareDevices.hoodServo.getPosition(), false);
            addBlankLine();

            addCaptionLine("Wings");
                addDataLog("Wings Down", Status.wingsDown, true);
                addDataLog("Wings position", wings.getPosition(), false);
                addDataLog("Wings angle", wings.getPositionDegrees(), false);
                addDataLog("Wings Servo Leader", HardwareDevices.wingsServoLeader.getPosition(), false);
                addDataLog("Wings Servo Follower", HardwareDevices.wingsServoFollower.getPosition(), false);
            addBlankLine();

            addCaptionLine("Tongue");
                addDataLog("Tongue Open", Status.tongueDown, true);
                addDataLog("Tongue position", tongue.tongueServos.getPosition(), false);
                addDataLog("Tongue angle", tongue.tongueServos.getPositionDegrees(), false);
                addDataLog("Tongue Servo Leader", HardwareDevices.tongueServoLeader.getPosition(), false);
                addDataLog("Tongue Servo Follower", HardwareDevices.tongueServoFollower.getPosition(), false);
            addBlankLine();

            addCaptionLine("Proboscis");
                addDataLog("Proboscis Down", Status.proboscisDown, true);
                addDataLog("Proboscis position", HardwareDevices.proboscisServo.getPosition(), false);
                addDataLog("Proboscis angle", HardwareDevices.proboscisServo.getPositionDegrees(), false);
            addBlankLine();

            addCaptionLine("Individual Power Draw");
            addBlankLine();

            addCaptionLine("Intake Power Draw");
                addDataLog("Intake Total Current", intake.getCurrent(), true);
                addDataLog("Intake Motor", HardwareDevices.intakeMotor.getCurrent(CurrentUnit.AMPS), false);
            addBlankLine();

            addCaptionLine("Turret Power Draw");
                addDataLog("Turret Total Current", turret.getCurrent(), true);
            addBlankLine();

            addCaptionLine("Flywheel Power Draw");
                addDataLog("Flywheel Total Current", flywheel.getCurrent(), true);
                addDataLog("Motor Flywheel Leader", HardwareDevices.flywheelMotorLeader.getCurrent(CurrentUnit.AMPS), true);
                addDataLog("Motor Flywheel Follower", HardwareDevices.flywheelMotorFollower.getCurrent(CurrentUnit.AMPS), true);
            addBlankLine();

            addCaptionLine("Drivetrain Power Draw");
                addDataLog("Drivetrain Total Current", drivetrain.getCurrent(), true);
                addDataLog("Drive Motor LF Current", HardwareDevices.leftFront.getCurrent(CurrentUnit.AMPS), true);
                addDataLog("Drive Motor RF Current", HardwareDevices.rightFront.getCurrent(CurrentUnit.AMPS), true);
                addDataLog("Drive Motor LB Current", HardwareDevices.leftBack.getCurrent(CurrentUnit.AMPS), true);
                addDataLog("Drive Motor RB Current", HardwareDevices.rightBack.getCurrent(CurrentUnit.AMPS), true);
            addBlankLine();

            addCaptionLine("Turret Power Draw");
            addDataLog("Turret Total Current", turret.getCurrent(), true);
            addBlankLine();

            displayEventTelemetry();
        }
        commitLoopData();
        panelsTelemetry.update(telemetry);
    }
}
