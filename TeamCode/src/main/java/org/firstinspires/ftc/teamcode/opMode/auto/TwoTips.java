//// Autonomous Package
//package org.firstinspires.ftc.teamcode.opMode.auto;
//
//// Autonomous Imports
//import com.pedropathing.api.Paths;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//
//// Pedro Pathing Imports
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.groups.Groups.sequential;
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
//public class TwoTips extends OpMode {
//
//    // Objects that need initialising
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
//    // Poses
//    private Pose
//          start = poseFactory.of(63, 7.5, 180),
//          startPose = poseFactory.of(59, 9, 180),
//          beforeGarden = poseFactory.of(20, 7, 180),
//          garden = poseFactory.of(10.5, 7, 180),
//          noMoreOverShoot = poseFactory.of(30, 11, 180),
//          shootAfterGarden = poseFactory.of(58, 9, 180),
//          moveInFrontOfFlower = poseFactory.of(30, 47, -90),
//          moveInFrontOfFlowerControl1 = poseFactory.of(12.63, 132.67, 0),
//          intakeFromFlowerPose = poseFactory.of(16.3, 48, -180),
//          backAwayFromFlower = poseFactory.of(16.7, 48, -180),
//          theProbiscusWillHitFlower = poseFactory.of(30, 50, -180),
//          goToTheFlowerAtTheTop = poseFactory.of(49, 126, 90),
//          goToTheFlowerAtTheTopControl1 = poseFactory.of(19, 141.5, 90),
//          goToTheFlowerAtTheTopControl2 = poseFactory.of(50, 86.3854, 90),
//          probiscisDoesNotHitFlower2 = poseFactory.of(49, 118, 90),
//          goIntoTopFlower = poseFactory.of(51, 127.25, 90),
//          jiggleTheTopFlower = poseFactory.of(51, 126.5, 90),
//          backUpFromTheTopFlower = poseFactory.of(51, 125, 90),
//          putTheProbiscusUp = poseFactory.of(51, 116, 90),
//          almostPark = poseFactory.of(13, 118, 90),
//          park = poseFactory.of(12, 120, 90);
//
//    public Path startPath() {
//        return Paths.line(start, startPose).constant(start);
//    }
//    public Path startToBeforeGarden() {
//        return Paths.line(start, beforeGarden).linear(start, beforeGarden);
//    }
//
//    public Path toGarden() {
//        return Paths.line(beforeGarden, garden).constant(garden.heading());
//    }
//
//    public Path moveOutOfTheBottomFlower() {
//        return Paths.line(noMoreOverShoot, garden).constant(garden.heading());
//    }
//
//    public Path gardenToShoot() {
//        return Paths.line(garden, noMoreOverShoot).constant(noMoreOverShoot.heading());
//    }
//
//    public Path shootToFlower() {
//        return Paths.curve(noMoreOverShoot, moveInFrontOfFlowerControl1, moveInFrontOfFlower).constant(noMoreOverShoot.heading());
//    }
//
//    public Path intakeFromFlower() {
//        return Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).tangent();
//    }
//
//    public Path backUpFromFlower() {
//        return Paths.line(intakeFromFlowerPose, backAwayFromFlower).reverseTangent();
//    }
//
//    public Path noHitProbiscusOnFlower() {
//        return Paths.line(backAwayFromFlower, theProbiscusWillHitFlower).constant(theProbiscusWillHitFlower.heading());
//    }
//
//    public Path moveInFrontOfFlower2() {
//        return Paths.curve(theProbiscusWillHitFlower, goToTheFlowerAtTheTopControl1, goToTheFlowerAtTheTopControl2, goToTheFlowerAtTheTop).constant(goToTheFlowerAtTheTop.heading());
//    }
//
//    public Path moveSoProbicisDoesNotHitFlower() {
//        return Paths.line(goToTheFlowerAtTheTop, probiscisDoesNotHitFlower2).constant(probiscisDoesNotHitFlower2.heading());
//    }
//
//    public Path moveInTheFlowerNumber2() {
//        return Paths.line(probiscisDoesNotHitFlower2, goToTheFlowerAtTheTop).constant(goToTheFlowerAtTheTop.heading());
//    }
//
//    public Path moveAllTheWayInTheFlowerNumber2() {
//        return Paths.line(goToTheFlowerAtTheTop, goIntoTopFlower).constant(goIntoTopFlower.heading());
//    }
//
//    public Path jiggleInAndOutOfTheFlower() {
//        return Paths.line(goIntoTopFlower, jiggleTheTopFlower).constant(jiggleTheTopFlower.heading());
//    }
//
//    public Path thePathThatPutsTheProboscisUp() {
//        return Paths.line(jiggleTheTopFlower, probiscisDoesNotHitFlower2).constant(jiggleTheTopFlower.heading());
//    }
//
//    public Path almostParkPath() {
//        return Paths.line(putTheProbiscusUp, almostPark).constant(almostPark.heading());
//    }
//
//    public Path park() {
//        return Paths.line(almostPark, park).constant(park.heading());
//    }
//
//
//    // Action Creation
//
//    // Path methods
//
//
//    @Override
//    public void init() { // runs when the init is pressed on the driver station
//        try { // this prevents it from crashing because of an issue with robot container
//            robotContainer = new RobotContainer(this);
//        } catch (InterruptedException e) {
//            throw new RuntimeException(e);
//        }
//
//        start = HelperFunctions.scalePose(start, start);
//        startPose = HelperFunctions.scalePose(startPose,start);
//        beforeGarden = HelperFunctions.scalePose(beforeGarden, start);
//        garden = HelperFunctions.scalePose(garden, start);
//        noMoreOverShoot =HelperFunctions.scalePose(noMoreOverShoot, start);
//        shootAfterGarden = HelperFunctions.scalePose(shootAfterGarden, start);
//        moveInFrontOfFlower = HelperFunctions.scalePose(moveInFrontOfFlower, start);
//        moveInFrontOfFlowerControl1 = HelperFunctions.scalePose(moveInFrontOfFlowerControl1, start);
//        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
//        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
//        goToTheFlowerAtTheTop = HelperFunctions.scalePose(goToTheFlowerAtTheTop, start);
//        goToTheFlowerAtTheTopControl1 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl1, start);
//        goToTheFlowerAtTheTopControl2 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl2, start);
//        theProbiscusWillHitFlower = HelperFunctions.scalePose(theProbiscusWillHitFlower, start);
//        probiscisDoesNotHitFlower2 = HelperFunctions.scalePose(probiscisDoesNotHitFlower2, start);
//        goIntoTopFlower = HelperFunctions.scalePose(goIntoTopFlower, start);
//        jiggleTheTopFlower = HelperFunctions.scalePose(jiggleTheTopFlower, start);
//        backUpFromTheTopFlower = HelperFunctions.scalePose(backUpFromTheTopFlower, start);
//        putTheProbiscusUp = HelperFunctions.scalePose(putTheProbiscusUp, start);
//        almostPark = HelperFunctions.scalePose(almostPark, start);
//        park = HelperFunctions.scalePose(park, start);
//
//
//        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
//            start = HelperFunctions.mirrorPoseAboutOrigin(start);
//            startPose = HelperFunctions.mirrorPoseAboutOrigin(startPose);
//            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
//            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
//            shootAfterGarden = HelperFunctions.mirrorPoseAboutOrigin(shootAfterGarden);
//            noMoreOverShoot =HelperFunctions.mirrorPoseAboutOrigin(noMoreOverShoot);
//            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
//            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
//            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
//            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
//            theProbiscusWillHitFlower = HelperFunctions.mirrorPoseAboutOrigin(theProbiscusWillHitFlower);
//            goToTheFlowerAtTheTop = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTop);
//            goToTheFlowerAtTheTopControl1 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl1);
//            goToTheFlowerAtTheTopControl2 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl2);
//            probiscisDoesNotHitFlower2 = HelperFunctions.mirrorPoseAboutOrigin(probiscisDoesNotHitFlower2);
//            goIntoTopFlower = HelperFunctions.mirrorPoseAboutOrigin(goIntoTopFlower);
//            jiggleTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(jiggleTheTopFlower);
//            backUpFromTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(backUpFromTheTopFlower);
//            putTheProbiscusUp = HelperFunctions.mirrorPoseAboutOrigin(putTheProbiscusUp);
//            almostPark = HelperFunctions.mirrorPoseAboutOrigin(almostPark);
//            park = HelperFunctions.mirrorPoseAboutOrigin(park);
//        }
//
//        robotContainer.init();
//
//        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels
//        Scheduler.reset(); // resets the command scheduler for the ivy follower
//
//        follower = PedroPathingConstants.create(hardwareMap);
//        follower.setPose(start); // Sets the starting pose for the robot
//        follower.update();
//
//        panelsTelemetry.debug("Status", "Initialized");
//        panelsTelemetry.debug("Alliance", Status.alliance);
//        panelsTelemetry.update(telemetry);
//    }
//
//    @Override
//    public void start() { // Runs when the start button is pressed on the driver station
//        follower.setPose(start);
//        robotContainer.start(this, false);
//        RobotContainer.HardwareDevices.turretMotor.setPower(0);
//
//    }
//
//    @Override
//    public void loop() { // Runs constantly while the opmode is active
//        follower.update(); // Updates that pathing follower to make the robot move in auto
//        robotContainer.positionProvider.updateGoalPose();
//        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
//        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
//        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
//        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function
//
//
//        // Log values to Panels and Driver Station
//        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
//        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
//        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
//        panelsTelemetry.debug("Holding", holding);
//
//        panelsTelemetry.debug("Path Number", pathState);
//        panelsTelemetry.debug("X", follower.pose().x());
//        panelsTelemetry.debug("Y", follower.pose().y());
//        panelsTelemetry.debug("Heading", follower.pose().heading());
//        panelsTelemetry.debug("Current Pose", Status.currentPose);
//        panelsTelemetry.debug("Starting Point Heading", startPose.heading());
//        panelsTelemetry.debug("Starting Pose Heading", start.heading());
//        panelsTelemetry.debug("Goal Pose", Status.goalPose);
//        panelsTelemetry.debug("Goal Pose get X", Status.goalPose.getX(DistanceUnit.CM));
//        panelsTelemetry.debug("Goal Pose get Y", Status.goalPose.getY(DistanceUnit.CM));
//        panelsTelemetry.debug("Current Pose X", Status.currentX);
//        panelsTelemetry.debug("Current Pose Y", Status.currentY);
//        panelsTelemetry.debug("Current Heading", Status.currentHeading);
//        panelsTelemetry.debug("angle to face the goal", robotContainer.turret.angleToFaceGoal);
//
//        panelsTelemetry.addData("Follower Mode", follower.mode());
//        panelsTelemetry.update(telemetry);
//
//
//    }
//    private Command autoRoutine() {
//        return sequential( // list of *commands* to run in a row when executed
//
////                waitMs(100),
////                follow(follower, toGarden()),
////                follow(follower, gardenToShoot()),
////                follow(follower, moveInFrontOfFlower2()),
////                waitMs(500),
////                shoot(),
////                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Tongue.POSITION_CHANGE_MS),
////                waitMs(400),
////                follow(follower, thePathThatPutsTheProboscisUp()),
////                waitMs(250),
////                follow(follower, shootToFlower()),
////                proboscisDown(),
////                follow(follower, intakeFromFlower()),
////                follow(follower, backUpFromFlower()),
////                follow(follower, intakeFromFlower()),
////                waitMs(800),
////                follow(follower, backUpFromFlower()),
////                follow(follower, noHitProbiscusOnFlower()),
////                waitMs(250),
////                proboscisUp(),
////                waitMs(50),
//                follow(follower, moveInFrontOfFlower2()),
//                waitMs(400),
//                shoot(),
//                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Tongue.POSITION_CHANGE_MS),
//                waitMs(500),
//                follow(follower, moveSoProbicisDoesNotHitFlower()),
//                waitMs(250),
//                proboscisDown(),
//                waitMs(250),
//                follow(follower, moveInTheFlowerNumber2()),
//                follow(follower, moveAllTheWayInTheFlowerNumber2()),
////                waitMs(250),
////                probiscusHitsFlower(),
////                waitMs(50),
////                proboscisDown(),
////                waitMs(50),
//                follow(follower, moveInTheFlowerNumber2()),
//                follow(follower, moveAllTheWayInTheFlowerNumber2()),
//                follow(follower, moveInTheFlowerNumber2()),
//                follow(follower, moveAllTheWayInTheFlowerNumber2()),
//                waitMs(500),
//                shoot(),
//                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
//                waitMs(500),
//                follow(follower, thePathThatPutsTheProboscisUp()),
//                waitMs(50),
//                proboscisUp(),
//                follow(follower, almostParkPath()),
//                follow(follower, park()),
//                waitMs(50),
//                stopSequence()
//
//        );
//    }
//    private void TwoTipPath() {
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
//                    follow(startPath(), START_WAIT_TIME);
//                }
//                break;
//            case 1:
//                if (hasActionRun()) {
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(startToBeforeGarden(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 2:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(toGarden(), WAIT);
//                }
//                break;
//            case 3:
//                if (hasActionRun()) {
//                    follow(gardenToShoot(), WAIT);
//                }
//                break;
//            case 4:
//                if (hasActionRun()) {
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(moveInFrontOfFlower2(), WAIT);
//                }
//                break;
//            case 5:
//                if (hasActionRun()) {
//                    follow(thePathThatPutsTheProboscisUp(), WAIT);
//                }
//                break;
//            case 6:
//                if (hasActionRun()) {
//                    follow(shootToFlower(), WAIT);
//                }
//                break;
//            case 7:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(intakeFromFlower(), WAIT);
//                }
//                break;
//            case 8:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(backUpFromFlower(), WAIT);
//                }
//                break;
//            case 9:
//                if (hasActionRun()) {
//                    follow(intakeFromFlower(), 600);
//                }
//                break;
//            case 10:
//                if (hasActionRun()) {
//                    follow(backUpFromFlower(), WAIT);
//                }
//                break;
//            case 11:
//                if (hasActionRun()) {
//                    follow(noHitProbiscusOnFlower(), WAIT);
//                }
//                break;
//            case 12:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.up();
//                    follow(moveInFrontOfFlower2(), WAIT);
//                }
//            case 13:
//                if (hasActionRun()) {
//                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
//                    follow(moveSoProbicisDoesNotHitFlower(), SHOOT_WAIT_TIME);
//                }
//                break;
//            case 14:
//                if (hasActionRun()) {
//                    robotContainer.proboscis.down();
//                    follow(moveInFrontOfFlower2(), WAIT);
//                }
//                break;
//            case 15:
//                if (hasActionRun()) {
//                    follow(moveAllTheWayInTheFlowerNumber2(), WAIT);
//                }
//                break;
//            case 16:
//                if (hasActionRun()) {
//
//                }
//                break;
//            case 17:
//                if (hasActionRun()) {
//
//                }
//                break;
//            case 18:
//                if (hasActionRun()) {
//
//                }
//                break;
//            case 19:
//                if (hasActionRun()) {
//
//                }
//            case 20:
//                if (hasActionRun()) {
//
//                }
//                break;
//            case 21:
//                if (hasActionRun()) {
//
//                }
//                break;
//            case 22:
//                if (hasActionRun()){
//
//                }
//                break;
//            case 23:
//                if (hasActionRun()){
//=
//                }
//                break;
//            case 24:
//                if (hasActionRun()){
//
//                }
//                break;
//            case 25:
//                if (hasActionRun()){
//                    follow(park(), WAIT);
//                }
//                break;
//            case 26:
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
//    @Override
//    public void stop() {
//        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
//        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, scaledPose.heading())));
//    }
//}