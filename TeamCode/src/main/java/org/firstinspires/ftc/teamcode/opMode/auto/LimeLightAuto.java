// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

// Autonomous Imports
import com.pedropathing.api.Paths;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// Pedro Pathing Imports
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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
import org.firstinspires.ftc.teamcode.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

@Autonomous
@Configurable // Allows you to configure in panels
public class LimeLightAuto extends OpMode {

    // Objects that need initialising
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
    boolean holding = false;
    ElapsedTime pathTimer = new ElapsedTime();
    int pathNumber = 1;
    public Limelight3A limelight;
    private LLResult result;


    // Poses
    private Pose start = poseFactory.of(38, 7, 180);
    private Pose startPose = poseFactory.of(39, 9, 180);
    private Pose beforeGarden = poseFactory.of(20, 7, 180);
    private Pose garden = poseFactory.of(10.5, 7, 180);
    private Pose shootAfterGarden = poseFactory.of(54, 9, 180);
    private Pose noHitHive = poseFactory.of(40, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(30, 47, -90);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(12.63, 132.67, 0);
    private Pose intakeFromFlowerPose = poseFactory.of(16.3, 48, -180);
    private Pose backAwayFromFlower = poseFactory.of(16.7, 48, -180);
    private Pose theProbiscusWillHitFlower = poseFactory.of(30, 50, -180);
    private Pose goToTheFlowerAtTheTop = poseFactory.of(49, 126, 90);
    private Pose goToTheFlowerAtTheTopControl1 = poseFactory.of(3.15, 84.37, 90);
    private Pose probiscisDoesNotHitFlower2 = poseFactory.of(49, 118, 90);
    private Pose goIntoTopFlower = poseFactory.of(51, 127.25, 90);
    private Pose jiggleTheTopFlower = poseFactory.of(51, 126.5, 90);
    private Pose backUpFromTheTopFlower = poseFactory.of(51, 125, 90);
    private Pose putTheProbiscusUp = poseFactory.of(51, 116, 90);
    private Pose threeTip = poseFactory.of(30, 71, 180);
    private Pose threeTipControl1 = poseFactory.of(28.3854, 122.204, 0);
    private Pose grabBallsForThreeTip = poseFactory.of(7, 71, 180);
    private Pose almostPark = poseFactory.of(13, 118, 90);
    private Pose park = poseFactory.of(12, 120, 90);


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

    public Path dontHitTheProbiscusOnTheFlower() {
        return Paths.line(jiggleTheTopFlower, probiscisDoesNotHitFlower2).constant(probiscisDoesNotHitFlower2.heading());
    }

    public Path getReadyToGetTheBallsForAThreeTip() {
        return Paths.curve(probiscisDoesNotHitFlower2, threeTipControl1, threeTip).linear(probiscisDoesNotHitFlower2, threeTip);
    }

    public Path grabAllianceBalls() {
        return Paths.line(threeTip, grabBallsForThreeTip).constant(grabBallsForThreeTip.heading());
    }

    public Path park() {
        return Paths.line(putTheProbiscusUp, park).constant(park.heading());
    }

    // Action Creation
    Command shoot() {
        return instant(() -> {
            robotContainer.tongue.tick();
        });
    }

    Command shootTwo() {
        return instant(() -> {
            robotContainer.tongue.halfWay();
            waitMs(Constants.Tongue.POSITION_CHANGE_MS * 2);
            robotContainer.tongue.down();
        });
    }

    Command proboscisDown() {
        return instant(() -> {
            robotContainer.proboscis.down();
        });
    }

    Command proboscisUp() {
        return instant(() -> {
            robotContainer.proboscis.up();
        });
    }

    Command probiscusHitsFlower() {
        return instant(() -> {
            robotContainer.proboscis.hitFlower();
        });
    }

    Command startSequence() {
        return instant(() -> {
            robotContainer.proboscis.up();
            robotContainer.wings.up();
            robotContainer.tongue.down();
            robotContainer.intake.on();
            Status.flywheelToggle = true;
        });
    }

    Command stopSequence() {
        return instant(() -> {
            robotContainer.proboscis.up();
            robotContainer.wings.up();
            robotContainer.tongue.down();
            robotContainer.intake.off();
            Status.flywheelToggle = false;
        });
    }

    // Path methods
    private Command startRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(50),
                startSequence(),
                waitMs(50),
                follow(follower, startPath()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, flowerAfterShoot()),
                proboscisDown(),
                waitMs(250),
                follow(follower, intakeFromFlower()),
                follow(follower, backAwayFromTheFlower()),
                follow(follower, intakeFromFlower()),
                follow(follower, backAwayFromTheFlower()),
                follow(follower, intakeFromFlower()),
                waitMs(500),
                follow(follower, backAwayFromTheFlower()),
                proboscisUp(),
                waitMs(250),
                follow(follower, putProbiscusUp()),
                follow(follower, shootathive()),
                waitMs(3100)

        );
    }
    private Command shootAtTheOtherSideOfTheHiveRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                follow(follower, goToSecondFlowerToShoot()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, dontHitTheProbiscusOnTheFlower()),
                proboscisUp(),
                waitMs(3100)
        );
    }

    private Command shootThenMoveToGardenToCollectMoreBallsRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, dontPinchTheBalls()),
                waitMs(50),
                follow(follower, toGarden()),
                waitMs(200),
                follow(follower, shootathive()),
                waitMs(3100)
        );
    }

    private Command shootTheGardenBallsRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                proboscisDown(),
                waitMs(250),
                follow(follower, goToSecondFlowerToShoot()),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, dontHitTheProbiscusOnTheFlower()),
                proboscisUp(),
                waitMs(250),
                follow(follower, park()),
                stopSequence()
        );
    }

    private Command lastAutoToGetAOneTipRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                proboscisDown(),
                waitMs(250),
                follow(follower, goToSecondFlowerToShoot()),
                follow(follower, goToSecondFlowerToShoot()),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, intakeFromFlowerAtTheTop()),
                waitMs(500),
                follow(follower, backUpFromTheTopFlower()),
                follow(follower, dontHitTheProbiscusOnTheFlower()),
                proboscisDown(),
                waitMs(250),
                follow(follower, shootathive()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, park()),
                stopSequence()
        );
    }

    private Command threeTip() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                follow(follower, getReadyToGetTheBallsForAThreeTip()),
                waitMs(50),
                follow(follower, grabAllianceBalls()),
                waitMs(200),
                follow(follower, goToSecondFlowerToShoot()),
                waitMs(600),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, park()),
                stopSequence()

        );
    }

    private Command parkRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                follow(follower, park()),
                stopSequence()

        );
    }

    @Override
    public void init() { // runs when the init is pressed on the driver station
        try { // this prevents it from crashing because of an issue with robot container
            robotContainer = new RobotContainer(this);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }

        start = HelperFunctions.scalePose(start, start);
        startPose = HelperFunctions.scalePose(startPose,start);
        beforeGarden = HelperFunctions.scalePose(beforeGarden, start);
        garden = HelperFunctions.scalePose(garden, start);
        noHitHive =HelperFunctions.scalePose(noHitHive, start);
        shootAfterGarden = HelperFunctions.scalePose(shootAfterGarden, start);
        moveInFrontOfFlower = HelperFunctions.scalePose(moveInFrontOfFlower, start);
        moveInFrontOfFlowerControl1 = HelperFunctions.scalePose(moveInFrontOfFlowerControl1, start);
        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
        threeTip = HelperFunctions.scalePose(threeTip, start);
        threeTipControl1 = HelperFunctions.scalePose(threeTipControl1, start);
        grabBallsForThreeTip = HelperFunctions.scalePose(grabBallsForThreeTip, start);
        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
        goToTheFlowerAtTheTop = HelperFunctions.scalePose(goToTheFlowerAtTheTop, start);
        goToTheFlowerAtTheTopControl1 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl1, start);
        theProbiscusWillHitFlower = HelperFunctions.scalePose(theProbiscusWillHitFlower, start);
        probiscisDoesNotHitFlower2 = HelperFunctions.scalePose(probiscisDoesNotHitFlower2, start);
        goIntoTopFlower = HelperFunctions.scalePose(goIntoTopFlower, start);
        jiggleTheTopFlower = HelperFunctions.scalePose(jiggleTheTopFlower, start);
        backUpFromTheTopFlower = HelperFunctions.scalePose(backUpFromTheTopFlower, start);
        putTheProbiscusUp = HelperFunctions.scalePose(putTheProbiscusUp, start);
        almostPark = HelperFunctions.scalePose(almostPark, start);
        park = HelperFunctions.scalePose(park, start);

        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            startPose = HelperFunctions.mirrorPoseAboutOrigin(startPose);
            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
            shootAfterGarden = HelperFunctions.mirrorPoseAboutOrigin(shootAfterGarden);
            noHitHive =HelperFunctions.mirrorPoseAboutOrigin(noHitHive);
            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            threeTip = HelperFunctions.mirrorPoseAboutOrigin(threeTip);
            threeTipControl1 = HelperFunctions.mirrorPoseAboutOrigin(threeTipControl1);
            grabBallsForThreeTip = HelperFunctions.mirrorPoseAboutOrigin(grabBallsForThreeTip);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            theProbiscusWillHitFlower = HelperFunctions.mirrorPoseAboutOrigin(theProbiscusWillHitFlower);
            goToTheFlowerAtTheTop = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTop);
            goToTheFlowerAtTheTopControl1 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl1);
            probiscisDoesNotHitFlower2 = HelperFunctions.mirrorPoseAboutOrigin(probiscisDoesNotHitFlower2);
            goIntoTopFlower = HelperFunctions.mirrorPoseAboutOrigin(goIntoTopFlower);
            jiggleTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(jiggleTheTopFlower);
            backUpFromTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(backUpFromTheTopFlower);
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
        limelight.start();
        schedule(startRoutine()); // This will schedule the auto routine that you had previously created to run in sequence
//        schedule(shootAtTheOtherSideOfTheHiveRoutine());
//        schedule(shootThenMoveToGardenToCollectMoreBallsRoutine());
//        schedule(shootTheGardenBallsRoutine());
//        schedule(lastAutoToGetAOneTipRoutine());
//        schedule(threeTip());
//        schedule(parkRoutine());


    }

    @Override
    public void loop() { // Runs constantly while the opmode is active
        follower.update(); // Updates that pathing follower to make the robot move in auto
        robotContainer.positionProvider.updateGoalPose();
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
        limelight.getLatestResult();
        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function

        if (robotContainer.limeLight.hiveNotTipped()) {
        schedule(shootThenMoveToGardenToCollectMoreBallsRoutine());
    } else {
        schedule(shootAtTheOtherSideOfTheHiveRoutine());
    }

      if (robotContainer.limeLight.hiveNotTipped()) {
        schedule(shootTheGardenBallsRoutine());
    } else {
        schedule(lastAutoToGetAOneTipRoutine());
    }

        if (shootAtTheOtherSideOfTheHiveRoutine().done()) {
           schedule(threeTip());
        } else {
          schedule(parkRoutine());
        }

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
        panelsTelemetry.debug("Holding", holding);

        panelsTelemetry.debug("Path Number", pathNumber);
        panelsTelemetry.debug("X", follower.pose().x());
        panelsTelemetry.debug("Y", follower.pose().y());
        panelsTelemetry.debug("Heading", follower.pose().heading());
        panelsTelemetry.debug("Current Pose", Status.currentPose);
        panelsTelemetry.debug("Starting Point Heading", startPose.heading());
        panelsTelemetry.debug("Starting Pose Heading", start.heading());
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

    @Override
    public void stop() {
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, scaledPose.heading())));
    }
}