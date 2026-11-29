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

import java.util.function.BooleanSupplier;

@Autonomous
@Configurable // Allows you to configure in panels
public class UpwardsOneTip extends OpMode {

    // Objects that need initialising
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
    private Pose2D startPose2D = HelperFunctions.audienceOriginToPedroPathing(new Pose2D(DistanceUnit.CM, -23, -163, AngleUnit.DEGREES, 90));
    private Pose start = poseFactory.of(63, 6.5, 180);
    private Pose startPose = poseFactory.of(59, 9, 180);
    private Pose beforeGarden = poseFactory.of(15, 7, 180);
    private Pose garden = poseFactory.of(7.5, 7, 180);
    private Pose shootAfterGarden = poseFactory.of(55, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(22, 53, 85);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(16, 11, 0);
    private Pose intakeFromFlowerPose = poseFactory.of(13, 53, -180);
    private Pose backAwayFromFlower = poseFactory.of(17, 53, -180);
    private Pose park = poseFactory.of(10, 105, -90);
    private Pose parkControlPoint1 = poseFactory.of(15.6, 60, 0);
    private Pose parkControlPoint2 = poseFactory.of(9, 60, 0);

    private Path
        startPath,
        startToBeforeGarden,
        toGarden,
        gardenToShoot,
        shootToFlower,
        intakeFromFlower,
        backUpFromFlower,
        goToPark;

    private Command
            startPathCommand,
            startToBeforeGardenCommand,
            toGardenCommand,
            gardenToShootCommand,
            shootToFlowerCommand,
            intakeFromFlowerCommand,
            backUpFromFlowerCommand,
            secondintakeFromFlowerCommand,
            secondbackUpFromFlowerCommand,
            goToParkCommand,
            shootCommand,
            proboscisDownCommand,
            proboscisUpCommand,
            startSequenceCommand;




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

    public Command pathCommand(int pathIndex){
        switch (pathIndex) {
            case 0:
                return startPathCommand;
            case 1:
                return startToBeforeGardenCommand;
            case 2:
                return toGardenCommand;
            case 3:
                return gardenToShootCommand;
            case 4:
                return shootToFlowerCommand;
            case 5:
                return intakeFromFlowerCommand;
            case 6:
                return backUpFromFlowerCommand;
            case 7:
                return secondintakeFromFlowerCommand;
            case 8:
                return secondbackUpFromFlowerCommand;
            case 9:
                return goToParkCommand;
            default:
                return startPathCommand;
        }
    }

    // Action Creation
    Command shoot() {
        shootCommand =
        instant(() -> {
            robotContainer.delayedActionManager.schedule(() -> robotContainer.tongue.tick(), Constants.Flywheel.SPINUP_MS);
        });
        return shootCommand;
    }

    Command proboscisDown() {
        proboscisDownCommand =
        instant(() -> {
            robotContainer.proboscis.down();
        });
        return proboscisDownCommand;
    }

    Command proboscisUp() {
        proboscisUpCommand =
        instant(() -> {
            robotContainer.proboscis.up();
        });
        return proboscisUpCommand;
    }

    Command startSequence() {
        startSequenceCommand =
        instant(() -> {
            robotContainer.proboscis.up();
            robotContainer.wings.up();
            robotContainer.tongue.down();
            robotContainer.intake.on();
            Status.flywheelToggle = true;
        });
        return startSequenceCommand;
    }

    Command getStartPathCommand() {
        startPathCommand = follow(follower, startPath());
        return startPathCommand;
    }

    Command getStartToBeforeGardenCommand() {
        startToBeforeGardenCommand = follow(follower, startToBeforeGarden());
        return startToBeforeGardenCommand;
    }

    Command getToGardenCommand() {
        toGardenCommand = follow(follower, toGarden());
        return toGardenCommand;
    }

    Command getGardenToShootCommand() {
        gardenToShootCommand = follow(follower, gardenToShoot());
        return gardenToShootCommand;
    }

    Command getShootToFlowerCommand() {
        shootToFlowerCommand = follow(follower, shootToFlower());
        return shootToFlowerCommand;
    }

    Command getIntakeFromFlowerCommand() {
        intakeFromFlowerCommand = follow(follower, intakeFromFlower());
        return intakeFromFlowerCommand;
    }

    Command getBackUpFromFlowerCommand() {
        backUpFromFlowerCommand = follow(follower, backUpFromFlower());
        return backUpFromFlowerCommand;
    }

    Command getSecondIntakeFromFlowerCommand() {
        secondintakeFromFlowerCommand = follow(follower, intakeFromFlower());
        return secondintakeFromFlowerCommand;
    }

    Command getSecondBackUpFromFlowerCommand() {
        secondbackUpFromFlowerCommand = follow(follower, backUpFromFlower());
        return secondbackUpFromFlowerCommand;
    }

    Command getGoToParkCommand() {
        goToParkCommand = follow(follower, goToPark());
        return goToParkCommand;
    }


    // Path methods
    private Command autoRoutine() {
        return sequential( // list of *commands* to run in a row when executed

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
        schedule(
                startSequence(),
                getStartPathCommand(),
                sequential(
                    shoot(),
                    waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2)
                ),
                getStartToBeforeGardenCommand(),
                sequential(
                    waitMs(500)
                ),
                getToGardenCommand(),
                sequential(
                    waitMs(500)
                ),
                getGardenToShootCommand(),
                sequential(
                    waitMs(500),
                    shoot(),
                    waitMs(Constants.Flywheel.SPINUP_MS + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2),
                    waitMs(500)
                ),
                getShootToFlowerCommand(),
                sequential(
                    waitMs(300),
                    proboscisDown()
                ),
                getIntakeFromFlowerCommand(),
                sequential(
                    waitMs(300)
                ),
                getBackUpFromFlowerCommand(),
                sequential(
                        waitMs(300)
                ),
                getSecondIntakeFromFlowerCommand(),
                sequential(
                        waitMs(1000)
                ),
                getSecondBackUpFromFlowerCommand(),
                sequential(
                    waitMs(500),
                    proboscisUp()
                ),
                getGoToParkCommand()); // This will schedule the commands that you had previously created to run in sequence

        pathTimer.reset();
    }

    @Override
    public void loop() { // Runs constantly while the opmode is active
        follower.update(); // Updates that pathing follower to make the robot move in auto

        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        robotContainer.positionProvider.updateWithPose2D(HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (follower.pose().heading()))));
        robotContainer.positionProvider.updateGoalPose();
        robotContainer.update(false); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal

        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function

        if (!follower.following()) {
            pathTimer.reset();
        }

        double distDiff = Math.abs(lastDistance - follower.remainingDistance());
        cancelPath = () -> (distDiff < ((7.5 / 1000.0) * robotContainer.CURRENT_LOOP_TIME_MS) && follower.following() && pathTimer.milliseconds() > 1000);
        if (cancelPath.getAsBoolean()) Scheduler.cancel(pathCommand(follower.pathIndex()));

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
        panelsTelemetry.debug("Path1", startPathCommand);
        panelsTelemetry.debug("calculatedPath", pathCommand(follower.pathIndex()));
        panelsTelemetry.addLine("");
        panelsTelemetry.debug("X", follower.pose().x());
        panelsTelemetry.debug("Y", follower.pose().y());
        panelsTelemetry.debug("Heading", follower.pose().heading());

        panelsTelemetry.addData("Follower Mode", follower.mode());
        panelsTelemetry.update(telemetry);


    }

    @Override
    public void stop() {
        Pose scaledPose = HelperFunctions.scalePose(follower.pose(), start);
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, scaledPose.heading())));
    }
}