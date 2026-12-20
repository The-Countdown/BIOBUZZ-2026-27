// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

// Autonomous Imports
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// Pedro Pathing Imports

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
public class PathTimerAuto extends OpMode {

    // Objects that need initializing
    private Follower follower;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
    private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file

    // File Variables
    ElapsedTime pathTimer = new ElapsedTime();
    ElapsedTime timeoutTimer = new ElapsedTime();
    double lastDistance = 0;
    Pose scaledPose = new Pose(0,0,0);
    BooleanSupplier cancelPath = () -> false;
    boolean actionRun = false;
    boolean holding = true;
    int pathState = 0;
    int START_WAIT_TIME = 500;
    int SHOOT_WAIT_TIME = 500;
    int INTAKE_WAIT_TIME = 500;


    // Poses
    private Pose start = poseFactory.of(63, 7.5, 180);
    private Pose startPose = poseFactory.of(59, 9, 180);
    private Pose beforeGarden = poseFactory.of(15, 7, 180);
    private Pose garden = poseFactory.of(10.5, 7, 180);
    private Pose noMoreOverShoot = poseFactory.of(55, 9, 180);
    private Pose shootAfterGarden = poseFactory.of(58, 9, 180);
    private Pose moveInFrontOfFlower = poseFactory.of(30, 49, -90);
    private Pose blockNectar = poseFactory.of(20, 14, 135);
    private Pose moveInFrontOfFlowerControl1 = poseFactory.of(19, 11, 0);
    private Pose intakeFromFlowerPose = poseFactory.of(16, 50, -180);
    private Pose backAwayFromFlower = poseFactory.of(17, 50, -180);
    private Pose theProbiscusWillHitFlower = poseFactory.of(30, 50, -180);
    private Pose park = poseFactory.of(8, 92, -90);
    private Pose parkControl1 = poseFactory.of(22.7174, 80.5398, 0);
    private Pose parkControl2 = poseFactory.of(13.2004, 73.4265, 0);
    private Pose parkControl3 = poseFactory.of(8.0102, 89.8049, 0);

    public Path startPath() {
        return Paths.line(start, startPose).constant(start);
    }
    public Path startToBeforeGarden() {
        return Paths.line(startPose, beforeGarden).linear(start, beforeGarden);
    }

    public Path toGarden() {
        return Paths.line(beforeGarden, garden).constant(garden.heading());
    }

    public Path gardenToShoot() {
        return Paths.line(garden, noMoreOverShoot).constant(noMoreOverShoot.heading());
    }

    public Path blockNectar() {
        return Paths.line(startPose, blockNectar).constant(blockNectar.heading());
    }

    public Path flowerToShoot() {
        return Paths.curve(theProbiscusWillHitFlower, moveInFrontOfFlowerControl1, noMoreOverShoot).constant(noMoreOverShoot.heading());
    }

    public Path shootToFlower() {
        return Paths.curve(noMoreOverShoot, moveInFrontOfFlowerControl1, moveInFrontOfFlower).constant(noMoreOverShoot.heading());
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

    public Path park() {
        return Paths.curve(noMoreOverShoot, moveInFrontOfFlowerControl1, park).constant(park.heading());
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
        blockNectar = HelperFunctions.scalePose(blockNectar, start);
        moveInFrontOfFlower = HelperFunctions.scalePose(moveInFrontOfFlower, start);
        moveInFrontOfFlowerControl1 = HelperFunctions.scalePose(moveInFrontOfFlowerControl1, start);
        intakeFromFlowerPose = HelperFunctions.scalePose(intakeFromFlowerPose, start);
        backAwayFromFlower = HelperFunctions.scalePose(backAwayFromFlower, start);
        theProbiscusWillHitFlower = HelperFunctions.scalePose(theProbiscusWillHitFlower, start);
        park = HelperFunctions.scalePose(park, start);
        parkControl1 = HelperFunctions.scalePose(parkControl1, start);
        parkControl2 = HelperFunctions.scalePose(parkControl2, start);
        parkControl3 = HelperFunctions.scalePose(parkControl3, start);


        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            startPose = HelperFunctions.mirrorPoseAboutOrigin(startPose);
            beforeGarden = HelperFunctions.mirrorPoseAboutOrigin(beforeGarden);
            garden = HelperFunctions.mirrorPoseAboutOrigin(garden);
            shootAfterGarden = HelperFunctions.mirrorPoseAboutOrigin(shootAfterGarden);
            blockNectar = HelperFunctions.mirrorPoseAboutOrigin(blockNectar);
            noMoreOverShoot =HelperFunctions.mirrorPoseAboutOrigin(noMoreOverShoot);
            moveInFrontOfFlower = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlower);
            moveInFrontOfFlowerControl1 = HelperFunctions.mirrorPoseAboutOrigin(moveInFrontOfFlowerControl1);
            intakeFromFlowerPose = HelperFunctions.mirrorPoseAboutOrigin(intakeFromFlowerPose);
            backAwayFromFlower = HelperFunctions.mirrorPoseAboutOrigin(backAwayFromFlower);
            theProbiscusWillHitFlower = HelperFunctions.mirrorPoseAboutOrigin(theProbiscusWillHitFlower);
            park = HelperFunctions.mirrorPoseAboutOrigin(park);
            parkControl1 = HelperFunctions.mirrorPoseAboutOrigin(parkControl1);
            parkControl2 = HelperFunctions.mirrorPoseAboutOrigin(parkControl2);
            parkControl3 = HelperFunctions.mirrorPoseAboutOrigin(parkControl3);
        }

        robotContainer.init();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels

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
        if (!noProgression) { timeoutTimer.reset(); }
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

    @Override
    public void stop() {
        blackboard.put("Robot Pose", HelperFunctions.pedroPathingToAudienceOrigin(new Pose2D(DistanceUnit.INCH, scaledPose.x(), scaledPose.y(), AngleUnit.RADIANS, (scaledPose.heading()))));
    }

    public void autonomousPathUpdate() {

        if (cancelPath.getAsBoolean()) {
            timeoutTimer.reset();

            robotContainer.proboscis.up();
            follower.hold(follower.pose());

            pathState++;
        }

        if (!follower.isBusy() && !holding){
            pathTimer.reset();
            holding = true;
            actionRun = false;
        }

        switch (pathState) {
            case 0:
                if (!actionRun){
                    robotContainer.proboscis.up();
                    robotContainer.wings.up();
                    robotContainer.tongue.down();
                    robotContainer.intake.on();
                    Status.flywheelToggle = true;
                    actionRun = true;
                }

                if (pathTimer.milliseconds() > START_WAIT_TIME && actionRun) {
                    follower.follow(startPath());
                    incrementPathState();
                }
                break;
            case 1:
                if (holding) {
                    if (!actionRun && pathTimer.milliseconds() > SHOOT_WAIT_TIME) {
                        robotContainer.tongue.tick();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2) {
                        follower.follow(startToBeforeGarden());
                        incrementPathState();
                    }
                }
                break;
            case 2:
                if (holding) {
                    if (!actionRun) {
                        pathTimer.reset();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > INTAKE_WAIT_TIME) {
                        follower.follow(toGarden());
                        incrementPathState();
                    }
                }
                break;
            case 3:
                if (holding) {
                    if (!actionRun) {
                        pathTimer.reset();
                        actionRun = true;
                    }
                    if (pathTimer.milliseconds() > INTAKE_WAIT_TIME) {
                        follower.follow(gardenToShoot());
                        incrementPathState();
                    }
                }
                break;
            case 4:
                if (holding) {
                    if (!actionRun) {
                        pathTimer.reset();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > SHOOT_WAIT_TIME) {
                        robotContainer.tongue.tick();
                        incrementPathState();
                    }

                    if (pathTimer.milliseconds() > SHOOT_WAIT_TIME + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2) {
                        follower.follow(shootToFlower());
                        incrementPathState();
                    }
                }
                break;
            case 5:
                if (holding) {
                    if (!actionRun) {
                        pathTimer.reset();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > 300) {
                        robotContainer.proboscis.down();
                        follower.follow(intakeFromFlower());
                        incrementPathState();
                    }
                }
                break;
            case 6:
                if (holding) {
                    follower.follow(backUpFromFlower());
                    incrementPathState();
                }
                break;
            case 7:
                if (holding) {
                    if (!actionRun) {
                        robotContainer.proboscis.up();
                        pathTimer.reset();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > 300) {
                    follower.follow(flowerToShoot());
                    incrementPathState();
                    }
                }
                break;
            case 8:
                if (holding) {
                    if (!actionRun) {
                        pathTimer.reset();
                        actionRun = true;
                    }

                    if (pathTimer.milliseconds() > SHOOT_WAIT_TIME) {
                        robotContainer.tongue.tick();
                        incrementPathState();
                    }

                    if (pathTimer.milliseconds() > SHOOT_WAIT_TIME + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS * 2) {
                        follower.follow(park());
                        incrementPathState();
                    }
                }
                break;
            case 9:
                robotContainer.proboscis.up();
                robotContainer.wings.up();
                robotContainer.tongue.down();
                robotContainer.intake.off();
                Status.flywheelToggle = false;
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
}