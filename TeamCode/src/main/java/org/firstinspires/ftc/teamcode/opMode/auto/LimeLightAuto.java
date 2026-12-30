//// Autonomous Package
//package org.firstinspires.ftc.teamcode.opMode.auto;
//
//// Autonomous Imports
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//
//// Pedro Pathing Imports
//import com.pedropathing.ivy.Scheduler;
//import static com.pedropathing.ivy.Scheduler.schedule;
//
//import com.pedropathing.follower.*;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.*;
//import com.pedropathing.paths.*;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
//import org.firstinspires.ftc.teamcode.main.Constants;
//import org.firstinspires.ftc.teamcode.pedroPathing.PedroPathingConstants;
//
//// Panels Imports
//import com.bylazar.configurables.annotations.Configurable;
//import com.bylazar.telemetry.PanelsTelemetry;
//import com.bylazar.telemetry.TelemetryManager;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//// Our Imports
//import org.firstinspires.ftc.teamcode.main.RobotContainer;
//import org.firstinspires.ftc.teamcode.main.Status;
//import org.firstinspires.ftc.teamcode.util.HelperFunctions;
//
//import java.util.function.BooleanSupplier;
//
//@Autonomous
//@Configurable // Allows you to configure in panels
//public class LimeLightAuto extends OpMode {
//
//    // Objects that need initialising
//    // Objects that need initializing
//    private Follower follower;
//    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
//    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
//    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file
//
//    // File Variables
//    ElapsedTime pathTimer = new ElapsedTime();
//    ElapsedTime timeoutTimer = new ElapsedTime();
//    double lastDistance = 0;
//    Pose scaledPose = new Pose(0, 0, 0);
//    BooleanSupplier cancelPath = () -> false;
//    boolean actionRun = false;
//    boolean holding = true;
//    int
//            pathState = 0,
//            START_WAIT_TIME = 500,
//            BEFORE_SHOOT_WAIT_TIME = 500,
//            SHOOT_WAIT_TIME = BEFORE_SHOOT_WAIT_TIME + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS,
//            INTAKE_WAIT_TIME = 200,
//            WAIT = 50;
//
//    @Override
//    public void init() { // runs when the init is pressed on the driver station
//        try { // this prevents it from crashing because of an issue with robot container
//            robotContainer = new RobotContainer(this);
//        } catch (InterruptedException e) {
//            throw new RuntimeException(e);
//        }
//
//        robotContainer.init();
//
//        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels
//        Scheduler.reset(); // resets the command scheduler for the ivy follower
//
//        follower = PedroPathingConstants.create(hardwareMap);
//        follower.setPose(robotContainer.paths.upHiveStart); // Sets the starting pose for the robot
//        follower.update();
//
//        panelsTelemetry.addData("Status", "Initialized");
//        panelsTelemetry.addData("Alliance", Status.alliance);
//        panelsTelemetry.update(telemetry);
//    }
//
//    @Override
//    public void start() { // Runs when the start button is pressed on the driver station
//        follower.setPose(robotContainer.paths.upHiveStart);
//        robotContainer.start(this, false);
//        RobotContainer.HardwareDevices.turretMotor.setPower(0);
//        pathTimer.reset();
//        timeoutTimer.reset();
//    }
//
//    @Override
//    public void loop() { // Runs constantly while the opmode is active
//        follower.update(); // Updates that pathing follower to make the robot move in auto
//
//        scaledPose = HelperFunctions.scalePose(follower.pose(), robotContainer.paths.upHiveStart);
//        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
//        robotContainer.positionProvider.updateGoalPose();
//        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
//
//        TheBestLimeLightPathThatIsBetterThanEveryoneElsesAndWillBringUsToWorldsPath(); // Updates all paths and actions that are scheduled in the switch statement
//
//        double distDiff = Math.abs(lastDistance - follower.remainingDistance());
//        boolean noProgression = (distDiff / robotContainer.CURRENT_LOOP_TIME_MS) < (2.5 / 1000.0);
//        if (!noProgression) {
//            timeoutTimer.reset();
//        }
//        cancelPath = () -> (noProgression && follower.following() && timeoutTimer.milliseconds() > 1000 && pathTimer.milliseconds() > 500);
//
//        lastDistance = follower.remainingDistance();
//
//        // Log values to Panels and Driver Station
//        panelsTelemetry.addData("Turret Target", robotContainer.turret.getTargetPosition());
//        panelsTelemetry.addData("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
//        panelsTelemetry.addData("Current Path", follower.pathIndex());
//        panelsTelemetry.addLine("");
//        panelsTelemetry.addData("holding", holding);
//        panelsTelemetry.addData("pathTimer", pathTimer);
//        panelsTelemetry.addData("timeoutTimer", timeoutTimer);
//        panelsTelemetry.addData("pathState", pathState);
//        panelsTelemetry.addData("actionRun", actionRun);
//        panelsTelemetry.addData("follower State", follower.mode());
//        panelsTelemetry.addLine("");
//        panelsTelemetry.addData("distDiff", distDiff);
//        panelsTelemetry.addData("diff threshold", (2.5 / 1000.0));
//        panelsTelemetry.addData("Distance to Endpoint", lastDistance);
//        panelsTelemetry.addData("Path Timer", pathTimer.milliseconds());
//        panelsTelemetry.addData("No Progress", noProgression);
//        panelsTelemetry.addData("Should Cancel", cancelPath.getAsBoolean());
//        panelsTelemetry.addLine("");
//        panelsTelemetry.addData("X", follower.pose().x());
//        panelsTelemetry.addData("Y", follower.pose().y());
//        panelsTelemetry.addData("Heading", follower.pose().heading());
//        panelsTelemetry.addData("Current Pose", Status.currentPose);
//        panelsTelemetry.addData("Goal Pose", Status.goalPose);
//        panelsTelemetry.addData("Goal Pose get X", Status.goalPose.getX(DistanceUnit.CM));
//        panelsTelemetry.addData("Goal Pose get Y", Status.goalPose.getY(DistanceUnit.CM));
//        panelsTelemetry.addData("Current Pose X", Status.currentX);
//        panelsTelemetry.addData("Current Pose Y", Status.currentY);
//        panelsTelemetry.addData("Current Heading", Status.currentHeading);
//        panelsTelemetry.addData("angle to face the goal", robotContainer.turret.angleToFaceGoal);
//
//        panelsTelemetry.addData("Follower Mode", follower.mode());
//        panelsTelemetry.update(telemetry);
//
//
//    }
//
//    private void TheBestLimeLightPathThatIsBetterThanEveryoneElsesAndWillBringUsToWorldsPath() {
////        if (cancelPath.getAsBoolean()) {
////            timeoutTimer.reset();
////            robotContainer.proboscis.up();
////            follower.hold(follower.pose());
////            pathState++;
////        }
//
//        if (!follower.isBusy() && !holding) {
//            pathTimer.reset();
//            holding = true;
//            actionRun = false;
//        }
//
//        switch (pathState) {
//            case 0:
//                if (!actionRun) {
//                    robotContainer.proboscis.up();
//                    robotContainer.wings.up();
//                    robotContainer.tongue.down();
//                    robotContainer.intake.on();
//                    Status.flywheelToggle = true;
//                    actionRun = true;
//
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.UHS_SUH(), SHOOT_WAIT_TIME + START_WAIT_TIME);
//                }
//                break;
//            case 1:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.SUH_BG(), WAIT);
//                }
//                break;
//            case 2:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.BG_G(), 100);
//                }
//                break;
//            case 3:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.G_SUH(), 2500);
//                }
//                break;
//            case 4:
//                if (hasActionRun()) {
//                    if (robotContainer.limeLight.hiveTipped()) {
//                        follow(robotContainer.paths.SUH_FSF(), WAIT);
//                    } else {
//                        delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                        follow(robotContainer.paths.SUH_FSF(), SHOOT_WAIT_TIME, 31);
//                    }
//                }
//                break;
//            case 5:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.FSF_SDH(), 0);
//                }
//                break;
//            case 6:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.HAL_SDH(), WAIT);
//                }
//                break;
//            case 7:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SDH_ITF(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 8:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.OTF_ITF(), WAIT);
//                }
//                break;
//            case 9:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ITF_OTF(), WAIT);
//                }
//                break;
//            case 10:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.OTF_ITF(), WAIT);
//                }
//                break;
//            case 11:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ITF_OTF(), WAIT);
//                }
//                break;
//            case 12:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.OTF_ITF(), WAIT);
//                }
//                break;
//            case 13:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ITF_SDH(), 400);
//                }
//            case 14:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.up();
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SDH_HAL(), 3000);
//                }
//                break;
//            case 15:
//                if (hasActionRun()) {
//                    if (robotContainer.limeLight.hiveTipped()) {
//                        follow(robotContainer.paths.HAL_FSF(), WAIT);
//                    } else {
//                        follow(robotContainer.paths.HAL_FSF(), WAIT, 50);
//                    }
//                }
//                break;
//            case 16:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.FSF_GAB(), WAIT);
//                }
//                break;
//            case 17:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.GAB_FSF(), INTAKE_WAIT_TIME);
//                }
//                break;
//            case 18:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.FSF_SUH(), 0);
//                }
//                break;
//            case 19:
//                if (hasActionRun()) {
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SUH_FSF(), SHOOT_WAIT_TIME);
//                }
//            case 20:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(robotContainer.paths.FSF_ISF(), INTAKE_WAIT_TIME);
//                }
//                break;
//            case 21:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ISF_OSF(), WAIT);
//                }
//                break;
//            case 22:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.OSF_ISF(), WAIT);
//                }
//                break;
//            case 23:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.ISF_OSF(), WAIT);
//                }
//                break;
//            case 24:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.OSF_ISF(), WAIT);
//                }
//                break;
//            case 25:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.ISF_OSF(), WAIT);
//                }
//                break;
//            case 26:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.OSF_ISF(), WAIT);
//                }
//                break;
//            case 27:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.ISF_FSF(), 400);
//                }
//                break;
//            case 28:
//                if (hasActionRun()){
//                    robotContainer.proboscis.up();
//                    follow(robotContainer.paths.FSF_SUH(), INTAKE_WAIT_TIME);
//                }
//                break;
//            case 29:
//                if (hasActionRun()){
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SUH_FSF(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 30:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.FSF_PC(), WAIT, 55);
//                }
//                break;
//            case 31:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(robotContainer.paths.FSF_ISF(), INTAKE_WAIT_TIME);
//                }
//                break;
//            case 32:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ISF_OSF(), WAIT, 35);
//                }
//                break;
//            case 35:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.OSF_ISF(), WAIT);
//                }
//                break;
//            case 36:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.ISF_OSF(), WAIT);
//                }
//                break;
//            case 37:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.OSF_ISF(), 600);
//                }
//                break;
//            case 38:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.ISF_FSF(), WAIT);
//                }
//                break;
//            case 39:
//                if (hasActionRun()){
//                    robotContainer.proboscis.up();
//                    follow(robotContainer.paths.FSF_SDH(), INTAKE_WAIT_TIME);
//                }
//                break;
//            case 40:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.HAL_SDH(), 0);
//                }
//                break;
//            case 41:
//                if (hasActionRun()){
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SDH_ITF(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 42:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.OTF_ITF(), WAIT);
//                }
//                break;
//            case 43:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ITF_OTF(), WAIT, 46);
//                }
//                break;
//            case 46:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.OTF_ITF(), 600);
//                }
//                break;
//            case 47:
//                if (hasActionRun()) {
//                    follow(robotContainer.paths.ITF_SDH(), WAIT);
//                }
//            case 48:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.up();
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.SDH_HAL(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 49:
//                if (hasActionRun()){
//                    if (robotContainer.limeLight.hiveTipped())
//                        follow(robotContainer.paths.HAL_PW(), WAIT, 55);
//                } else {
//                    follow(robotContainer.paths.FSF_GAB(), WAIT);
//                }
//                break;
//            case 50:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.GAB_FSF(), WAIT);
//                }
//                break;
//            case 51:
//                if (hasActionRun()){
//                    follow(robotContainer.paths.FSF_SDH(), WAIT);
//                }
//                break;
//            case 52:
//                if (hasActionRun()){
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(robotContainer.paths.HAL_PW(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 53:
//                robotContainer.proboscis.up();
//                robotContainer.wings.up();
//                robotContainer.tongue.down();
//                robotContainer.intake.off();
//                Status.flywheelToggle = false;
//                follower.stop();
//                break;
//            default:
//                telemetry.addLine("Defaulted!");
//                robotContainer.proboscis.up();
//                robotContainer.wings.up();
//                robotContainer.tongue.down();
//                robotContainer.intake.off();
//                Status.flywheelToggle = false;
//                follower.stop();
//                break;
//
//        }
//    }
//
//    public void incrementPathState() {
//        pathTimer.reset();
//        timeoutTimer.reset();
//        holding = false;
//        actionRun = false;
//        pathState++;
//    }
//
//    public void incrementPathState(int pathNum) {
//        pathTimer.reset();
//        timeoutTimer.reset();
//        holding = false;
//        actionRun = false;
//        pathState = pathNum;
//    }
//
//    public void follow(Path path, int delayMs) {
//        if (delayMs != 0) {
//            robotContainer.delayedActionManager.schedule(() -> {
//                follower.follow(path);
//                incrementPathState();
//            }, delayMs);
//        } else {
//            follower.follow(path);
//            incrementPathState();
//        }
//    }
//
//    public void follow(Path path, int delayMs, int pathNum) {
//        if (delayMs != 0) {
//            robotContainer.delayedActionManager.schedule(() -> {
//                follower.follow(path);
//                incrementPathState(pathNum);
//            }, delayMs);
//        } else {
//            follower.follow(path);
//            incrementPathState(pathNum);
//        }
//    }
//
//    public boolean pathFinished() {
//        return holding;
//    }
//
//    public boolean hasActionRun() {
//        if (holding && !actionRun) {
//            actionRun = true;
//            return true;
//        }
//        return false;
//    }
//
//    public void delayAction(Runnable action, int delayMs) {
//        robotContainer.delayedActionManager.schedule(action, delayMs);
//    }
//
//
//    @Override
//    public void stop() {
//        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), robotContainer.paths.upHiveStart);
//        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (scaledPose.heading()))));
//    }
//}