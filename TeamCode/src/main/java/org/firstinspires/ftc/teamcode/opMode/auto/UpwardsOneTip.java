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
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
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

import java.util.function.BooleanSupplier;

@Autonomous
@Configurable // Allows you to configure in panels
public class UpwardsOneTip extends OpMode {

    // Objects that need initializing
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
    boolean holding = false;
    ElapsedTime pathTimer = new ElapsedTime();
    double lastDistance = 0;
    BooleanSupplier cancelPath = () -> {return false;};


    // Poses
    private Pose start = poseFactory.of(63, 7.5, 180);
    private Pose startPose = poseFactory.of(59, 9, 180);
    private Pose beforeGarden = poseFactory.of(18, 7, 180);
    private Pose garden = poseFactory.of(10.5, 7, 180);
    private Pose noMoreOverShoot = poseFactory.of(50, 9, 180);
    private Pose shootAfterGarden = poseFactory.of(57, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(23, 50, 180);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(19, 11, 180);
    private Pose intakeFromFlowerPose = poseFactory.of(14, 50, 180);
    private Pose backAwayFromFlower = poseFactory.of(16, 50, 180);
    private Pose park = poseFactory.of(13, 105, -90);
    private Pose parkControlPoint1 = poseFactory.of(18.6, 60, 0);
    private Pose parkControlPoint2 = poseFactory.of(12, 60, 0);
    private Pose scaledPose;

    private Path
        startPath,
        startToBeforeGarden,
        toGarden,
        gardenToShoot,
        shootToFlower,
        intakeFromFlower,
        backUpFromFlower,
        goToPark;



    public Path startPath() {
        startPath = Paths.line(start, startPose).constant(start);
        return startPath;
    }
    public Path startToBeforeGarden() {
        startToBeforeGarden = Paths.line(start, beforeGarden).linear(start, beforeGarden);
        return startToBeforeGarden;
    }

    public Path toGarden() {
        toGarden = Paths.line(beforeGarden, garden).linear(beforeGarden, garden);
        return toGarden;
    }

    public Path gardenToShoot() {
        gardenToShoot = Paths.line(garden, shootAfterGarden).reverseTangent();
        return gardenToShoot;
    }

    public Path shootToFlower() {
        shootToFlower = Paths.curve(shootAfterGarden, moveInFrontOfFlowerControl1, moveInFrontOfFlower).tangent();
        return shootToFlower;
    }

    public Path intakeFromFlower() {
        intakeFromFlower = Paths.line(moveInFrontOfFlower, intakeFromFlowerPose).tangent();
        return intakeFromFlower;
    }

    public Path backUpFromFlower() {
        backUpFromFlower = Paths.line(intakeFromFlowerPose, backAwayFromFlower).reverseTangent();
        return backUpFromFlower;
    }

    public Path goToPark() {
        goToPark = Paths.curve(backAwayFromFlower, parkControlPoint1, parkControlPoint2, park).reverseTangent();
        return goToPark;
    }

    public Path pathCommand(int pathIndex){
        switch (pathIndex) {
            case 0:
                return startPath;
            case 1:
                return startToBeforeGarden;
            case 2:
                return toGarden;
            case 3:
                return gardenToShoot;
            case 4:
                return shootToFlower;
            case 5:
                return intakeFromFlower;
            case 6:
                return backUpFromFlower;
            case 7:
                return intakeFromFlower;
            case 8:
                return backUpFromFlower;
            case 9:
                return goToPark;
            default:
                return startPath;
        }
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
                race(parallel(waitUntil(() -> (cancelPath.getAsBoolean())), follow(follower, startPath()))),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2),
                race(parallel(waitUntil(() -> (cancelPath.getAsBoolean())), follow(follower, startToBeforeGarden()))),
                waitMs(500),
                follow(follower, toGarden()),
                waitMs(500),
                follow(follower, gardenToShoot()),
                waitMs(500),
                shoot(),
                waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2),
                waitMs(500),
                follow(follower, shootToFlower()),
                waitMs(300),
                proboscisDown(),
                follow(follower, intakeFromFlower()),
                follow(follower, backUpFromFlower()),
                follow(follower, intakeFromFlower()),
                waitMs(1000),
                follow(follower, backUpFromFlower()),
                proboscisUp(),
                waitMs(500),
                follow(follower, goToPark())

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
        park = HelperFunctions.scalePose(park, start);
        parkControlPoint1 = HelperFunctions.scalePose(parkControlPoint1, start);
        parkControlPoint2 = HelperFunctions.scalePose(parkControlPoint2, start);

        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            startPose = HelperFunctions.mirrorPoseAboutOrigin(startPose);
            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
            noMoreOverShoot =HelperFunctions.mirrorPoseAboutOrigin(noMoreOverShoot);
            shootAfterGarden = HelperFunctions.mirrorPoseAboutOrigin(shootAfterGarden);
            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            park = HelperFunctions.mirrorPoseAboutOrigin(park);
            parkControlPoint1 = HelperFunctions.mirrorPoseAboutOrigin(parkControlPoint1);
            parkControlPoint2 = HelperFunctions.mirrorPoseAboutOrigin(parkControlPoint2);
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
        pathTimer.reset();

    }

    @Override
    public void loop() { // Runs constantly while the opmode is active
        follower.update(); // Updates that pathing follower to make the robot move in auto

        scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.positionProvider.updateGoalPose();
        robotContainer.update(false); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal

        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function

        if (!follower.following()) {
            pathTimer.reset();
        }

        // TODO: make path timer only start when it first gets jammed so that this will only happen when it is true for longer than 1000 not just true and the path is running for more than a second
        double distDiff = Math.abs(lastDistance - follower.remainingDistance());
        cancelPath = () -> (distDiff < ((5 / 1000.0) * robotContainer.CURRENT_LOOP_TIME_MS) && follower.following() && pathTimer.milliseconds() > 1000);
//        if (cancelPath.getAsBoolean()) Scheduler.cancel(follow(follower, pathCommand(follower.pathIndex())));

        lastDistance = follower.remainingDistance();

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
        panelsTelemetry.debug("Holding", holding);
        panelsTelemetry.addLine("");
        panelsTelemetry.debug("distDiff", distDiff);
        panelsTelemetry.debug("Distance to Endpoint", lastDistance);
        panelsTelemetry.debug("Current Path", follower.pathIndex());
        panelsTelemetry.debug("Should Cancel", cancelPath.getAsBoolean());
        panelsTelemetry.addLine("");
        panelsTelemetry.debug("Path1", follow(follower, startPath()));
        panelsTelemetry.debug("calculatedPath", follow(follower, pathCommand(follower.pathIndex())));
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

    @Override
    public void stop() {
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (scaledPose.heading()))));
    }
}