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
public class TwoTips extends OpMode {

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
    private Pose beforeGarden = poseFactory.of(18, 7, 180);
    private Pose garden = poseFactory.of(10.5, 7, 180);
    private Pose noMoreOverShoot = poseFactory.of(54, 9, 180);
    private Pose shootAfterGarden = poseFactory.of(57, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(23, 47, 180);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(19, 11, 180);
    private Pose intakeFromFlowerPose = poseFactory.of(14, 47, 180);
    private Pose backAwayFromFlower = poseFactory.of(19, 47, 180);
    private Pose noHitHive = poseFactory.of(13, 200, 90);
    private Pose goToTheFlowerAtTheTop = poseFactory.of(50, 124, 90);
    private Pose goToTheFlowerAtTheTopControl1 = poseFactory.of(19, 141.5, 90);
    private Pose goToTheFlowerAtTheTopControl2 = poseFactory.of(50, 86.3854, 90);
    private Pose goIntoTopFlower = poseFactory.of(48.5, 130, 90);
    private Pose jiggleTheTopFlower = poseFactory.of(48.5, 128, 90);
    private Pose backUpFromTheTopFlower = poseFactory.of(48.5, 130, 90);
    private Pose putTheProbiscusUp = poseFactory.of(48.5, 113.7524, 90);
    private Pose park = poseFactory.of(12, 111.7182, -90);

    public Path startPath() {
        return Paths.line(start, startPose).constant(Math.toRadians(start.heading()));
    }
    public Path startToBeforeGarden() {
        return Paths.line(start, beforeGarden).linear(start, beforeGarden);
    }

    public Path toGarden() {
        return Paths.line(beforeGarden, garden).linear(beforeGarden, garden);
    }

    public Path dontOverShoot() {
        return Paths.line(garden, noMoreOverShoot).reverseTangent();
    }

    public Path gardenToShoot() {
        return Paths.line(noMoreOverShoot, shootAfterGarden).reverseTangent();
    }

    public Path shootToFlower() {
        return Paths.curve(shootAfterGarden, moveInFrontOfFlowerControl1, moveInFrontOfFlower).constant(Math.toRadians(moveInFrontOfFlower.heading()));
    }

    public Path intakeFromFlower() {
        return Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).tangent();
    }

    public Path backUpFromFlower() {
        return Paths.line(intakeFromFlowerPose, backAwayFromFlower).reverseTangent();
    }

    public Path goAlmostToTopFlower() {
        return Paths.line(backAwayFromFlower, noHitHive).tangent();
    }

    public Path goToTheFlower() {
        return Paths.curve(backAwayFromFlower, goToTheFlowerAtTheTopControl1, goToTheFlowerAtTheTopControl2, goToTheFlowerAtTheTop).constant(Math.toRadians(goToTheFlowerAtTheTop.heading()));
    }

    public Path moveInTheFlowerNumber2() {
        return Paths.line(goToTheFlowerAtTheTop, goIntoTopFlower).tangent();
    }

    public Path jiggleInAndOutOfTheFlower1() {
        return Paths.line(goIntoTopFlower, jiggleTheTopFlower).reverseTangent();
    }

    public Path thePathThatPutsTheProboscisUp() {
        return Paths.line(jiggleTheTopFlower, backUpFromTheTopFlower).reverseTangent();
    }

    public Path parkPath() {
        return Paths.line(putTheProbiscusUp, park).reverseTangent();
    }

    // Action Creation
    Command shoot() {
        return instant(() -> {
            robotContainer.delayedActionManager.schedule(() -> robotContainer.tongue.tick(), Constants.Flywheel.SPINUP_MS);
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

    Command startSequence() {
        return instant(() -> {
            robotContainer.proboscis.up();
            robotContainer.wings.up();
            robotContainer.tongue.down();
            robotContainer.intake.on();
            Status.flywheelToggle = true;
        });
    }

    // Path methods
    private Command autoRoutine() {
        return sequential( // list of *commands* to run in a row when executed
                startSequence(),
                waitMs(200),
                follow(follower, startPath()),
                waitMs(300),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2),
                follow(follower, startToBeforeGarden()),
                waitMs(200),
                follow(follower, toGarden()),
                waitMs(500),
                follow(follower, dontOverShoot()),
                waitMs(300),
                follow(follower, gardenToShoot()),
                waitMs(500),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2),
                proboscisDown(),
                waitMs(200),
                follow(follower, shootToFlower()),
                waitMs(200),
                follow(follower, intakeFromFlower()),
                follow(follower, backUpFromFlower()),
                follow(follower, intakeFromFlower()),
                waitMs(1000),
                follow(follower, backUpFromFlower()),
//                follow(follower, goAlmostToTopFlower()),
                waitMs(200),
                follow(follower, goToTheFlower()),
                waitMs(200),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS),
                follow(follower, moveInTheFlowerNumber2()),
                follow(follower, jiggleInAndOutOfTheFlower1()),
                follow(follower, moveInTheFlowerNumber2()),
                waitMs(800),
                follow(follower, thePathThatPutsTheProboscisUp()),
                proboscisUp(),
                follow(follower, parkPath())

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
        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
        goToTheFlowerAtTheTop = HelperFunctions.scalePose(goToTheFlowerAtTheTop, start);
        goToTheFlowerAtTheTopControl1 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl1, start);
        goToTheFlowerAtTheTopControl2 = HelperFunctions.scalePose(goToTheFlowerAtTheTopControl2, start);
        noHitHive = HelperFunctions.scalePose(noHitHive, start);
        goIntoTopFlower = HelperFunctions.scalePose(goIntoTopFlower, start);
        jiggleTheTopFlower = HelperFunctions.scalePose(jiggleTheTopFlower, start);
        backUpFromTheTopFlower = HelperFunctions.scalePose(backUpFromTheTopFlower, start);
        putTheProbiscusUp = HelperFunctions.scalePose(putTheProbiscusUp, start);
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
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            noHitHive = HelperFunctions.mirrorPoseAboutOrigin(noHitHive);
            goToTheFlowerAtTheTop = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTop);
            goToTheFlowerAtTheTopControl1 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl1);
            goToTheFlowerAtTheTopControl2 = HelperFunctions.mirrorPoseAboutOrigin(goToTheFlowerAtTheTopControl2);
            goIntoTopFlower = HelperFunctions.mirrorPoseAboutOrigin(goIntoTopFlower);
            jiggleTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(jiggleTheTopFlower);
            backUpFromTheTopFlower = HelperFunctions.mirrorPoseAboutOrigin(backUpFromTheTopFlower);
            putTheProbiscusUp = HelperFunctions.mirrorPoseAboutOrigin(putTheProbiscusUp);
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
        robotContainer.update(false); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function


        // Log values to Panels and Driver Station
//        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
//        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
//        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
//        panelsTelemetry.debug("Holding", holding);

//        panelsTelemetry.debug("Path Number", pathNumber);
//        panelsTelemetry.debug("X", follower.pose().x());
//        panelsTelemetry.debug("Y", follower.pose().y());
//        panelsTelemetry.debug("Heading", follower.pose().heading());
//        panelsTelemetry.debug("Current Pose", Status.currentPose);
//        panelsTelemetry.debug("Goal Pose", Status.goalPose);
//        panelsTelemetry.debug("Goal Pose get X", Status.goalPose.getX(DistanceUnit.CM));
//        panelsTelemetry.debug("Goal Pose get Y", Status.goalPose.getY(DistanceUnit.CM));
        panelsTelemetry.debug("Current Pose X", Status.currentX);
        panelsTelemetry.debug("Current Pose Y", Status.currentY);
        panelsTelemetry.debug("Current Heading", Status.currentHeading);
//        panelsTelemetry.debug("angle to face the goal", robotContainer.turret.angleToFaceGoal);

        panelsTelemetry.addData("Follower Mode", follower.mode());
        panelsTelemetry.update(telemetry);


    }

    @Override
    public void stop() {
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, scaledPose.heading())));
    }
}