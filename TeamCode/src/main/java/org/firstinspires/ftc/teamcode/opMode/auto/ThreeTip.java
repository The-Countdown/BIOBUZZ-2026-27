// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

// Autonomous Imports
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// Pedro Pathing Imports
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.follower.*;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.*;
import com.pedropathing.paths.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.main.Constants;
import org.firstinspires.ftc.teamcode.pedroPathing.PedroPathingConstants;

// Panels Imports
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.util.ElapsedTime;

// Our Imports
import org.firstinspires.ftc.teamcode.main.RobotContainer;
import org.firstinspires.ftc.teamcode.main.Status;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

import java.util.function.BooleanSupplier;

@Autonomous
@Configurable // Allows you to configure in panels
public class ThreeTip extends OpMode {

    // Objects that need initialising
    // Objects that need initializing
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
    ElapsedTime pathTimer = new ElapsedTime();
    ElapsedTime timeoutTimer = new ElapsedTime();
    double lastDistance = 0;
    Pose scaledPose = new Pose(0, 0, 0);
    BooleanSupplier cancelPath = () -> false;
    boolean actionRun = false;
    boolean holding = true;
    int
            pathState = 0,
            START_WAIT_TIME = 500,
            BEFORE_SHOOT_WAIT_TIME = 500,
            SHOOT_WAIT_TIME = BEFORE_SHOOT_WAIT_TIME + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS,
            INTAKE_WAIT_TIME = 250;
    // Poses
    private Pose
            start = poseFactory.of(38, 7, 180),
            startPose = poseFactory.of(39, 9, 180),
            beforeGarden = poseFactory.of(20, 7, 180),
            garden = poseFactory.of(10.5, 7, 180),
            shootAfterGarden = poseFactory.of(54, 9, 180),
            noHitHive = poseFactory.of(40, 9, 180),
            noHitHiveControl1 = poseFactory.of(23, 23, 0),
            moveInFrontOfFlower = poseFactory.of(30, 47, -90),
            moveInFrontOfFlowerControl1 = poseFactory.of(20, 47, 0),
            intakeFromFlowerPose = poseFactory.of(16, 48, -180),
            backAwayFromFlower = poseFactory.of(16.5, 48, -180),
            theProbiscusWillHitFlower = poseFactory.of(30, 50, -180),
            goToTheFlowerAtTheTop = poseFactory.of(49, 126, 90),
            goToTheFlowerAtTheTopControl1 = poseFactory.of(3.15, 84.37, 90),
            probiscisDoesNotHitFlower2 = poseFactory.of(49, 118, 90),
            goIntoTopFlower = poseFactory.of(51, 127.25, 90),
            jiggleTheTopFlower = poseFactory.of(51, 126.5, 90),
            backUpFromFlower2 = poseFactory.of(51, 125, 90),
            backUpFromFlower2Control1 = poseFactory.of(18, 125.24, 180),
            putTheProbiscusUp = poseFactory.of(51, 116, 90),
            threeTip = poseFactory.of(30, 71, 180),
            threeTipControl1 = poseFactory.of(28.3854, 122.204, 0),
            grabBallsForThreeTip = poseFactory.of(10, 71, 180),
            almostPark = poseFactory.of(13, 118, 90),
            park = poseFactory.of(12, 120, 90);


    public Path startPath() {
        return Paths.line(start, startPose).constant(start.heading());
    }

    public Path flowerAfterShoot() {
        return Paths.curve(startPose, moveInFrontOfFlowerControl1, moveInFrontOfFlower).constant(startPose.heading());
    }

    public Path intakeFromFlower() {
        return Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).constant(intakeFromFlowerPose.heading());
    }

    public Path backAwayFromTheFlower() {
        return Paths.line(intakeFromFlowerPose, backAwayFromFlower).constant(backAwayFromFlower.heading());
    }

    public Path putProbiscusUp() {
        return Paths.line(backAwayFromFlower, theProbiscusWillHitFlower).constant(theProbiscusWillHitFlower.heading());
    }

    public Path shootathive() {
        return Paths.line(putTheProbiscusUp, noHitHive).linear(putTheProbiscusUp, noHitHive);
    }

    public Path dontHitTheHiveWithThreeTip() {
        return Paths.curve(threeTip, noHitHiveControl1, noHitHive).constant(noHitHive.heading());
    }

    public Path dontPinchTheBalls() {
        return Paths.line(noHitHive, beforeGarden).constant(beforeGarden.heading());
    }

    public Path toGarden() {
        return Paths.line(beforeGarden, garden).constant(garden.heading());
    }

    public Path goToSecondFlowerToShoot() {
        return Paths.curve(noHitHive, goToTheFlowerAtTheTopControl1, goToTheFlowerAtTheTop).linear(noHitHive, goToTheFlowerAtTheTop);
    }

    public Path intakeFromFlowerAtTheTop() {
        return Paths.line(goToTheFlowerAtTheTop, goIntoTopFlower).constant(goIntoTopFlower.heading());
    }

    public Path backUpFromTheTopFlower() {
        return Paths.line(goIntoTopFlower, jiggleTheTopFlower).constant(jiggleTheTopFlower.heading());
    }

    public Path goToBeforeGardenAfterSecondFlower() {
        return Paths.curve(goIntoTopFlower, backUpFromFlower2Control1, backUpFromFlower2).constant(backUpFromFlower2.heading());
    }

    public Path goToSecondFlowerAfterGarden() {
        return Paths.curve(backUpFromFlower2, backUpFromFlower2Control1, goIntoTopFlower).constant(backUpFromFlower2.heading());
    }

    public Path dontHitTheProbiscusOnTheFlower() {
        return Paths.line(jiggleTheTopFlower, probiscisDoesNotHitFlower2).constant(probiscisDoesNotHitFlower2.heading());
    }

    public Path getReadyToGetTheBallsForAThreeTip() {
        return Paths.curve(probiscisDoesNotHitFlower2, threeTipControl1, threeTip).linear(probiscisDoesNotHitFlower2, threeTip);
    }

    public Path grabAllianceBalls() {
        return Paths.line(threeTip, grabBallsForThreeTip).constant(grabBallsForThreeTip.heading());
    }

    public Path backUpFromGrabbingTheAllianceBalls() {
        return Paths.line(grabBallsForThreeTip, threeTip).constant(grabBallsForThreeTip.heading());
    }

    public Path park() {
        return Paths.line(putTheProbiscusUp, park).constant(park.heading());
    }

    @Override
    public void init() { // runs when the init is pressed on the driver station
        try { // this prevents it from crashing because of an issue with robot container
            robotContainer = new RobotContainer(this);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }

        start = HelperFunctions.scalePose(start, start);
        startPose = HelperFunctions.scalePose(startPose, start);
        beforeGarden = HelperFunctions.scalePose(beforeGarden, start);
        garden = HelperFunctions.scalePose(garden, start);
        noHitHive = HelperFunctions.scalePose(noHitHive, start);
        noHitHiveControl1 = HelperFunctions.scalePose(noHitHiveControl1, start);
        shootAfterGarden = HelperFunctions.scalePose(shootAfterGarden, start);
        moveInFrontOfFlower = HelperFunctions.scalePose(moveInFrontOfFlower, start);
        moveInFrontOfFlowerControl1 = HelperFunctions.scalePose(moveInFrontOfFlowerControl1, start);
        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
        threeTip = HelperFunctions.scalePose(threeTip, start);
        threeTipControl1 = HelperFunctions.scalePose(threeTipControl1, start);
        grabBallsForThreeTip = HelperFunctions.scalePose(grabBallsForThreeTip, start);
        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
        backUpFromFlower2Control1 = HelperFunctions.scalePose(backUpFromFlower2Control1, start);
        goToTheFlowerAtTheTop = HelperFunctions.scalePose(goToTheFlowerAtTheTop, start);
        goToTheFlowerAtTheTopControl1 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl1, start);
        theProbiscusWillHitFlower = HelperFunctions.scalePose(theProbiscusWillHitFlower, start);
        probiscisDoesNotHitFlower2 = HelperFunctions.scalePose(probiscisDoesNotHitFlower2, start);
        goIntoTopFlower = HelperFunctions.scalePose(goIntoTopFlower, start);
        jiggleTheTopFlower = HelperFunctions.scalePose(jiggleTheTopFlower, start);
        backUpFromFlower2 = HelperFunctions.scalePose(backUpFromFlower2, start);
        putTheProbiscusUp = HelperFunctions.scalePose(putTheProbiscusUp, start);
        almostPark = HelperFunctions.scalePose(almostPark, start);
        park = HelperFunctions.scalePose(park, start);

        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            startPose = HelperFunctions.mirrorPoseAboutOrigin(startPose);
            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
            shootAfterGarden = HelperFunctions.mirrorPoseAboutOrigin(shootAfterGarden);
            noHitHive = HelperFunctions.mirrorPoseAboutOrigin(noHitHive);
            noHitHiveControl1 = HelperFunctions.mirrorPoseAboutOrigin(noHitHiveControl1);
            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            threeTip = HelperFunctions.mirrorPoseAboutOrigin(threeTip);
            threeTipControl1 = HelperFunctions.mirrorPoseAboutOrigin(threeTipControl1);
            grabBallsForThreeTip = HelperFunctions.mirrorPoseAboutOrigin(grabBallsForThreeTip);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            backUpFromFlower2Control1 = HelperFunctions.mirrorPoseAboutOrigin(backUpFromFlower2Control1);
            theProbiscusWillHitFlower = HelperFunctions.mirrorPoseAboutOrigin(theProbiscusWillHitFlower);
            goToTheFlowerAtTheTop = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTop);
            goToTheFlowerAtTheTopControl1 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl1);
            probiscisDoesNotHitFlower2 = HelperFunctions.mirrorPoseAboutOrigin(probiscisDoesNotHitFlower2);
            goIntoTopFlower = HelperFunctions.mirrorPoseAboutOrigin(goIntoTopFlower);
            jiggleTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(jiggleTheTopFlower);
            backUpFromFlower2 = HelperFunctions.mirrorPoseAboutOrigin(backUpFromFlower2);
            putTheProbiscusUp = HelperFunctions.mirrorPoseAboutOrigin(putTheProbiscusUp);
            almostPark = HelperFunctions.mirrorPoseAboutOrigin(almostPark);
            park = HelperFunctions.mirrorPoseAboutOrigin(park);
        }

        robotContainer.init();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels
        Scheduler.reset(); // resets the command scheduler for the ivy follower

        follower = PedroPathingConstants.create(hardwareMap);
        follower.setPose(start); // Sets the starting pose for the robot
        follower.update();

        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.debug("Alliance", Status.alliance);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void start() { // Runs when the start button is pressed on the driver station
        follower.setPose(start);
        robotContainer.start(this, false);
        RobotContainer.HardwareDevices.turretMotor.setPower(0);
        pathTimer.reset();
        timeoutTimer.reset();
    }

    @Override
    public void loop() { // Runs constantly while the opmode is active
        follower.update(); // Updates that pathing follower to make the robot move in auto
        robotContainer.positionProvider.updateGoalPose();
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal

        ThreeTipPath(); // Updates all paths and actions that are scheduled in the switch statement

        double distDiff = Math.abs(lastDistance - follower.remainingDistance());
        boolean noProgression = (distDiff / robotContainer.CURRENT_LOOP_TIME_MS) < (2.5 / 1000.0);
        if (!noProgression) {
            timeoutTimer.reset();
        }
        cancelPath = () -> (noProgression && follower.following() && timeoutTimer.milliseconds() > 4000 && pathTimer.milliseconds() > 1000);

        lastDistance = follower.remainingDistance();

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
        panelsTelemetry.debug("Current Path", follower.pathIndex());
        panelsTelemetry.addLine("");
        panelsTelemetry.addData("holding", holding);
        panelsTelemetry.addData("pathTimer", pathTimer);
        panelsTelemetry.addData("timeoutTimer", timeoutTimer);
        panelsTelemetry.addData("pathState", pathState);
        panelsTelemetry.addData("actionRun", actionRun);
        panelsTelemetry.addData("follower State", follower.mode());
        panelsTelemetry.addLine("");
        panelsTelemetry.debug("distDiff", distDiff);
        panelsTelemetry.debug("diff threshold", (2.5 / 1000.0));
        panelsTelemetry.debug("Distance to Endpoint", lastDistance);
        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
        panelsTelemetry.debug("No Progress", noProgression);
        panelsTelemetry.debug("Should Cancel", cancelPath.getAsBoolean());
        panelsTelemetry.addLine("");
        panelsTelemetry.debug("X", follower.pose().x());
        panelsTelemetry.debug("Y", follower.pose().y());
        panelsTelemetry.debug("Heading", follower.pose().heading());
        panelsTelemetry.debug("Current Pose", Status.currentPose);
        panelsTelemetry.debug("Goal Pose", Status.goalPose);
        panelsTelemetry.debug("Goal Pose get X", Status.goalPose.getX(DistanceUnit.CM));
        panelsTelemetry.debug("Goal Pose get Y", Status.goalPose.getY(DistanceUnit.CM));
        panelsTelemetry.debug("Current Pose X", Status.currentX);
        panelsTelemetry.debug("Current Pose Y", Status.currentY);
        panelsTelemetry.debug("Current Heading", Status.currentHeading);
        panelsTelemetry.debug("angle to face the goal", robotContainer.turret.angleToFaceGoal);

        panelsTelemetry.addData("Follower Mode", follower.mode());
        panelsTelemetry.update(telemetry);


    }

    private void ThreeTipPath() {
//        if (cancelPath.getAsBoolean()) {
//            timeoutTimer.reset();
//            robotContainer.proboscis.up();
//            follower.hold(follower.pose());
//            pathState++;
//        }

        if (!follower.isBusy() && !holding) {
            pathTimer.reset();
            holding = true;
            actionRun = false;
        }

        switch (pathState) {
            case 0:
                if (!actionRun) {
                    robotContainer.proboscis.up();
                    robotContainer.wings.up();
                    robotContainer.tongue.down();
                    robotContainer.intake.on();
                    Status.flywheelToggle = true;
                    actionRun = true;

                    follow(startPath(), START_WAIT_TIME);
                }
                break;
            case 1:
                if (holding && !actionRun) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(flowerAfterShoot(), SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 2:
                if (holding && !actionRun) {
                    follow(intakeFromFlower(), 50);
                    robotContainer.proboscis.down();
                    actionRun = true;
                }
                break;
            case 3:
                if (holding && !actionRun) {
                    follow(backAwayFromTheFlower(), 50);
                    actionRun = true;
                }
                break;
            case 4:
                pathState = 6;
                break;
            case 5:
                pathState = 6;
                break;
            case 6:
                if (holding && !actionRun) {
                    follow(intakeFromFlower(), 50);
                    actionRun = true;
                }
                break;
            case 7:
                if (holding && !actionRun) {
                    follow(backAwayFromTheFlower(), 50);
                    actionRun = true;
                }
                break;
            case 8:
                if (holding && !actionRun) {
                    follow(putProbiscusUp(), 50);
                    actionRun = true;
                }
                break;
            case 9:
                if (holding && !actionRun) {
                    robotContainer.proboscis.up();
                    follow(dontHitTheHiveWithThreeTip(), INTAKE_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 10:
                if (holding && !actionRun) {
                    follow(putProbiscusUp(), 50);
                    actionRun = true;
                }
                break;
            case 11:
                if (holding && !actionRun) {
                    robotContainer.proboscis.down();
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(goToSecondFlowerToShoot(), SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 12:
                if (holding && !actionRun) {
                    follow(intakeFromFlowerAtTheTop(), 50);
                    actionRun = true;
                }
                break;
            case 13:
                if (holding && !actionRun) {
                    follow(backUpFromTheTopFlower(), 50);
                    actionRun = true;
                }
                break;
            case 14:
                if (holding && !actionRun) {
                    follow(intakeFromFlowerAtTheTop(), 50);
                    actionRun = true;
                }
                break;
            case 15:
                if (holding && !actionRun) {
                    follow(backUpFromTheTopFlower(), 50);
                    actionRun = true;
                }
                break;
            case 16:
                if (holding && !actionRun) {
                    follow(intakeFromFlowerAtTheTop(), 300);
                    actionRun = true;
                }
                break;
            case 17:
                if (System.currentTimeMillis() - robotContainer.startTimeMs >= 10000 && holding && !actionRun) {
                    if(true){
                        delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                        follow(getReadyToGetTheBallsForAThreeTip(), 50);
                        actionRun = true;
                    } else {
                        follow(park(), 0);
                        pathState = 23;
                    }
                }
                break;
            case 18:
                if(holding && !actionRun){
                    robotContainer.proboscis.up();
                    follow(grabAllianceBalls(), 50);
                    actionRun = true;
                }
                break;
            case 19:
                if(holding && !actionRun){
                    follow(backUpFromGrabbingTheAllianceBalls(), 50);
                    actionRun = true;
                }
                break;
            case 20:
                if(holding && !actionRun){
                    follow(dontHitTheHiveWithThreeTip(), SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 21:
                if(holding && !actionRun){
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(dontPinchTheBalls(), 50);
                    actionRun = true;
                }
                break;
            case 22:
                if(holding && !actionRun){
                    follow(toGarden(), 50);
                    actionRun = true;
                }
                break;
            case 23:
                if(holding && !actionRun){
                    follow(shootathive(), SHOOT_WAIT_TIME);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 24:
                if(holding && !actionRun){
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(park(), 0);
                    actionRun = true;
                }
                break;
            case 25:
                if (holding && !actionRun) {
                    robotContainer.proboscis.up();
                    robotContainer.wings.up();
                    robotContainer.tongue.down();
                    robotContainer.intake.off();
                    Status.flywheelToggle = false;
                    follower.stop();
                }
                break;
            default:
                telemetry.addLine("Defaulted!");
                robotContainer.proboscis.up();
                robotContainer.wings.up();
                robotContainer.tongue.down();
                robotContainer.intake.off();
                Status.flywheelToggle = false;
                follower.stop();
                break;

        }
    }

    public void incrementPathState() {
        pathTimer.reset();
        timeoutTimer.reset();
        holding = false;
        actionRun = false;
        pathState++;
    }

    public void follow(Path path, int delayMs) {
        if (delayMs != 0) {
            robotContainer.delayedActionManager.schedule(() -> {
                follower.follow(path);
                incrementPathState();
            }, delayMs);
        } else {
            follower.follow(path);
            incrementPathState();
        }
    }

    public void delayAction(Runnable action, int delayMs) {
        robotContainer.delayedActionManager.schedule(action, delayMs);
    }


    @Override
    public void stop() {
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, scaledPose.heading())));
    }
}