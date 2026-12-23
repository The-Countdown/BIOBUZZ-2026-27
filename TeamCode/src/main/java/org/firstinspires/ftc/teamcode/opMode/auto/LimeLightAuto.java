// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

// Autonomous Imports
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// Pedro Pathing Imports
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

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
public class LimeLightAuto extends OpMode {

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
            INTAKE_WAIT_TIME = 200;
    // Poses
    private Pose
            start = poseFactory.of(38, 7, 180),
            startPose = poseFactory.of(39, 9, 180),
            beforeGarden = poseFactory.of(20, 7, 180),
            garden = poseFactory.of(10.5, 7, 180),
            shootAfterGarden = poseFactory.of(54, 9, 180),
            noHitHive = poseFactory.of(40, 9, 180),
            moveInFrontOfFlower = poseFactory.of(30, 47, -90),
            moveInFrontOfFlowerControl1 = poseFactory.of(12.63, 132.67, 0),
            intakeFromFlowerPose = poseFactory.of(16.3, 48, -180),
            backAwayFromFlower = poseFactory.of(16.7, 48, -180),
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
            grabBallsForThreeTip = poseFactory.of(7, 71, 180),
            almostPark = poseFactory.of(13, 118, 90),
            park = poseFactory.of(12, 120, 90);


    public Path startPath() {
        return Paths.line(start, startPose).constant(start.heading());
    }

    public Path flowerAfterShoot() {
        return Paths.line(startPose, moveInFrontOfFlower).constant(startPose.heading());
    }

    public Path intakeFromFlower() {
        return Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).constant(intakeFromFlowerPose.heading());
    }

    public Path backAwayFromTheFlower() {
        return Paths.line(intakeFromFlowerPose, backAwayFromFlower).constant(backAwayFromFlower.heading());
    }

    public Path putProbiscusUp() {
        return Paths.line(backAwayFromFlower, putTheProbiscusUp).constant(putTheProbiscusUp.heading());
    }

    public Path shootathive() {
        return Paths.line(putTheProbiscusUp, noHitHive).linear(putTheProbiscusUp, noHitHive);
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

        scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.positionProvider.updateGoalPose();
        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal

        autonomousPathUpdate(); // Updates all paths and actions that are scheduled in the switch statement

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

    private void autonomousPathUpdate() {
        if (cancelPath.getAsBoolean()) {
            timeoutTimer.reset();
            robotContainer.proboscis.up();
            follower.hold(follower.pose());
            pathState++;
        }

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
                    delayAction(() -> robotContainer.proboscis.down(), Constants.Tongue.POSITION_CHANGE_MS);
                    follow(intakeFromFlower(), 0);
                    follow(backAwayFromTheFlower(), 0);
                    follow(intakeFromFlower(), 0);
                    follow(backAwayFromTheFlower(), 0);
                    follow(intakeFromFlower(), 0);
                    follow(backAwayFromTheFlower(), 500);
                    follow(putProbiscusUp(), 0);
                    delayAction(() -> robotContainer.proboscis.up(), Constants.Tongue.POSITION_CHANGE_MS);
                    follow(shootathive(), INTAKE_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 3:
                if (holding && !actionRun && robotContainer.limeLight.hiveNotTipped()) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(dontPinchTheBalls(), 100);
                    follow(toGarden(), SHOOT_WAIT_TIME);
                    actionRun = true;
                } else {
                    follow(goToSecondFlowerToShoot(), SHOOT_WAIT_TIME);
                }
                break;
            case 4:
                if (holding && !actionRun && robotContainer.limeLight.hiveNotTipped()) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    delayAction(() -> robotContainer.proboscis.down(), Constants.Tongue.POSITION_CHANGE_MS);
                    follow(intakeFromFlowerAtTheTop(), 0);
                    follow(backUpFromTheTopFlower(), 0);
                    follow(intakeFromFlowerAtTheTop(), 0);
                    follow(backUpFromTheTopFlower(), 0);
                    follow(intakeFromFlowerAtTheTop(), 1000);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    actionRun = true;
                }

                break;
            case 5:
                if (holding && !actionRun && robotContainer.limeLight.hiveNotTipped()) {
                    follow(backUpFromTheTopFlower(), 0);
                    follow(goToBeforeGardenAfterSecondFlower(), 0);
                    actionRun = true;
                } else if(time >= 10){
                    follow(getReadyToGetTheBallsForAThreeTip(), 0);
                    follow(grabAllianceBalls(), 500);
                    follow(backUpFromGrabbingTheAllianceBalls(), 0);
                    follow(shootathive(), SHOOT_WAIT_TIME);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(dontPinchTheBalls(), 100);
                    follow(toGarden(), SHOOT_WAIT_TIME);
                    follow(shootathive(), SHOOT_WAIT_TIME);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(park(), 0);
                    robotContainer.proboscis.up();
                    robotContainer.wings.up();
                    robotContainer.tongue.down();
                    robotContainer.intake.off();
                    Status.flywheelToggle = false;
                    follower.stop();
                    actionRun = false;
                } else {
                    follow(park(), 0);
                    robotContainer.proboscis.up();
                    robotContainer.wings.up();
                    robotContainer.tongue.down();
                    robotContainer.intake.off();
                    Status.flywheelToggle = false;
                    follower.stop();
                    actionRun = false;
                }
                break;
            case 6:
                if (holding && !actionRun && robotContainer.limeLight.hiveNotTipped()) {
                    robotContainer.proboscis.up();
                    follow(dontPinchTheBalls(), 100);
                    follow(toGarden(), Constants.Tongue.POSITION_CHANGE_MS);
                    follow(goToSecondFlowerAfterGarden(), 100);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 7:
                if (holding && !actionRun && !robotContainer.limeLight.hiveNotTipped() && time >= 10) {
                    follow(getReadyToGetTheBallsForAThreeTip(), 0);
                    follow(grabAllianceBalls(), 500);
                    follow(backUpFromGrabbingTheAllianceBalls(), 0);
                    follow(goToSecondFlowerToShoot(), SHOOT_WAIT_TIME);
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(park(), 0);
                } else {
                    follow(park(), 0);
                }
                    break;
            case 8:
                robotContainer.proboscis.up();
                robotContainer.wings.up();
                robotContainer.tongue.down();
                robotContainer.intake.off();
                Status.flywheelToggle = false;
                follower.stop();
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
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (scaledPose.heading()))));
    }
}