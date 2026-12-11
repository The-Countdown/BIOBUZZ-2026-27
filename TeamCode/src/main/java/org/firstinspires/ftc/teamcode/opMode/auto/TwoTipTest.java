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
import org.firstinspires.ftc.teamcode.util.HelperFunctions;

@Autonomous
@Configurable // Allows you to configure in panels
public class TwoTipTest extends OpMode {

    // Objects that need initialising
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
    boolean holding = false;
    ElapsedTime pathTimer = new ElapsedTime();
    int pathNumber = 1;


    // Poses
    private Pose start = poseFactory.of(63, 7.5, 180);
    private Pose startPose = poseFactory.of(59, 9, 180);
    private Pose beforeGarden = poseFactory.of(22, 7, 180);
    private Pose garden = poseFactory.of(10.5, 7, 180);
    private Pose noMoreOverShoot = poseFactory.of(55, 9, 180);
    private Pose shootAfterGarden = poseFactory.of(58, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(30, 48, -90);
    private Pose blockNectar = poseFactory.of(20, 14, 135);
    private Pose shootAfterFirstTip = poseFactory.of(30, 127, 90);
    private Pose shootAfterFirstTipControl1 = poseFactory.of(19, 11, 0);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(19, 11, 0);
    private Pose intakeFromFlowerPose = poseFactory.of(16.3, 48, -180);
    private Pose backAwayFromFlower = poseFactory.of(17.3, 48, -180);
    private Pose theProbiscusWillHitFlower = poseFactory.of(30, 48, -180);
    private Pose goToTheFlowerAtTheTop = poseFactory.of(49, 126, 90);
    private Pose goToTheFlowerAtTheTopControl1 = poseFactory.of(19, 141.5, 90);
    private Pose goToTheFlowerAtTheTopControl2 = poseFactory.of(50, 86.3854, 90);
    private Pose probiscisDoesNotHitFlower2 = poseFactory.of(49, 118, 90);
    private Pose goIntoTopFlower = poseFactory.of(49, 127.25, 90);
    private Pose jiggleTheTopFlower = poseFactory.of(49, 126.5, 90);
    private Pose backUpFromTheTopFlower = poseFactory.of(49, 125, 90);
    private Pose putTheProbiscusUp = poseFactory.of(49, 120, 90);
    private Pose almostPark = poseFactory.of(13, 118, 90);
    private Pose park = poseFactory.of(13, 120, 90);

    public Path startPath() {
        return Paths.line(start, startPose).constant(start);
    }
    public Path startToBeforeGarden() {
        return Paths.line(start, beforeGarden).constant(beforeGarden.heading());
    }

    public Path toGarden() {
        return Paths.line(beforeGarden, garden).constant(garden.heading());
    }

    public Path gardenThenShoot() {
        return Paths.line(beforeGarden, noMoreOverShoot).constant(noMoreOverShoot.heading());
    }

    public Path blockTheNectar() {
        return Paths.line(blockNectar, beforeGarden).constant(beforeGarden.heading());
    }

    public Path shootThenGarden() {
        return Paths.line(noMoreOverShoot, blockNectar).constant(blockNectar.heading());
    }

    public Path shootAfterGarden() {
        return Paths.curve(noMoreOverShoot, shootAfterFirstTipControl1, shootAfterFirstTip).constant(shootAfterFirstTip.heading());
    }

    public Path moveInFrontOfFlower() {
        return Paths.line(shootAfterFirstTip, moveInFrontOfFlower).reverseTangent();
    }

    public Path intakeFromFlower() {
        return Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).tangent();
    }

    public Path backUpFromFlower() {
        return Paths.line(intakeFromFlowerPose, backAwayFromFlower).reverseTangent();
    }

    public Path noHitProbiscusOnFlower() {
        return Paths.line(backAwayFromFlower, theProbiscusWillHitFlower).constant(theProbiscusWillHitFlower.heading());
    }

    public Path moveInFrontOfFlower2() {
        return Paths.curve(theProbiscusWillHitFlower, goToTheFlowerAtTheTopControl1, goToTheFlowerAtTheTopControl2, goToTheFlowerAtTheTop).constant(goToTheFlowerAtTheTop.heading());
    }

    public Path moveSoProbicisDoesNotHitFlower() {
        return Paths.line(goToTheFlowerAtTheTop, probiscisDoesNotHitFlower2).constant(probiscisDoesNotHitFlower2.heading());
    }

    public Path moveInTheFlowerNumber2() {
        return Paths.line(probiscisDoesNotHitFlower2, goToTheFlowerAtTheTop).constant(goToTheFlowerAtTheTop.heading());
    }

    public Path moveAllTheWayInTheFlowerNumber2() {
        return Paths.line(goToTheFlowerAtTheTop, goIntoTopFlower).constant(goIntoTopFlower.heading());
    }

    public Path jiggleInAndOutOfTheFlower() {
        return Paths.line(goIntoTopFlower, jiggleTheTopFlower).constant(jiggleTheTopFlower.heading());
    }

    public Path thePathThatPutsTheProboscisUp() {
        return Paths.line(jiggleTheTopFlower, backUpFromTheTopFlower).constant(jiggleTheTopFlower.heading());
    }

    public Path almostParkPath() {
        return Paths.line(putTheProbiscusUp, almostPark).constant(almostPark.heading());
    }

    public Path park() {
        return Paths.line(almostPark, park).constant(park.heading());
    }


    // Action Creation
    Command shoot() {
        return instant(() -> {
            robotContainer.tongue.tick();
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
    private Command autoRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(50),
                follow(follower, startPath()),
                waitMs(1000),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(500),
                follow(follower, startToBeforeGarden()),
                waitMs(200),
                follow(follower, gardenThenShoot()),
                waitMs(400),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(250),
                proboscisDown(),
                waitMs(50),
                follow(follower, shootThenGarden()),
                waitMs(500),
                follow(follower, blockTheNectar()),
                follow(follower, toGarden()),
                waitMs(250),
                proboscisUp(),
                waitMs(50),
                follow(follower, shootAfterGarden()),
                waitMs(400),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(200),
                follow(follower, moveInFrontOfFlower()),
                proboscisDown(),
                waitMs(250),
                follow(follower, intakeFromFlower()),
                waitMs(250),
                probiscusHitsFlower(),
                waitMs(250),
                proboscisDown(),
                waitMs(500),
                follow(follower, noHitProbiscusOnFlower()),
                proboscisUp(),
                waitMs(250),
                follow(follower, moveInFrontOfFlower2()),
                waitMs(400),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(200),
                follow(follower, moveSoProbicisDoesNotHitFlower()),
                proboscisDown(),
                waitMs(250),
                follow(follower, moveInTheFlowerNumber2()),
                follow(follower, moveAllTheWayInTheFlowerNumber2()),
                waitMs(250),
                waitMs(250),
                probiscusHitsFlower(),
                waitMs(250),
                proboscisDown(),
                waitMs(500),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, thePathThatPutsTheProboscisUp()),
                waitMs(50),
                proboscisUp(),
                waitMs(50),
                follow(follower, almostParkPath()),
                follow(follower, park()),
                waitMs(50),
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
        noMoreOverShoot =HelperFunctions.scalePose(noMoreOverShoot, start);
        shootAfterGarden = HelperFunctions.scalePose(shootAfterGarden, start);
        moveInFrontOfFlower = HelperFunctions.scalePose(moveInFrontOfFlower, start);
        moveInFrontOfFlowerControl1 = HelperFunctions.scalePose(moveInFrontOfFlowerControl1, start);
        blockNectar = HelperFunctions.scalePose(blockNectar, start);
        shootAfterFirstTip = HelperFunctions.scalePose(shootAfterFirstTip, start);
        shootAfterFirstTipControl1 = HelperFunctions.scalePose(shootAfterFirstTipControl1, start);
        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
        goToTheFlowerAtTheTop = HelperFunctions.scalePose(goToTheFlowerAtTheTop, start);
        goToTheFlowerAtTheTopControl1 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl1, start);
        goToTheFlowerAtTheTopControl2 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl2, start);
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
            noMoreOverShoot =HelperFunctions.mirrorPoseAboutOrigin(noMoreOverShoot);
            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
            blockNectar = HelperFunctions.mirrorPoseAboutOrigin(blockNectar);
            shootAfterFirstTip = HelperFunctions.mirrorPoseAboutOrigin(shootAfterFirstTip);
            shootAfterFirstTipControl1 = HelperFunctions.mirrorPoseAboutOrigin(shootAfterFirstTipControl1);
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            theProbiscusWillHitFlower = HelperFunctions.mirrorPoseAboutOrigin(theProbiscusWillHitFlower);
            goToTheFlowerAtTheTop = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTop);
            goToTheFlowerAtTheTopControl1 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl1);
            goToTheFlowerAtTheTopControl2 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl2);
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
        schedule(autoRoutine()); // This will schedule the auto routine that you had previously created to run in sequence

    }

    @Override
    public void loop() { // Runs constantly while the opmode is active
        follower.update(); // Updates that pathing follower to make the robot move in auto
        robotContainer.positionProvider.updateGoalPose();
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function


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