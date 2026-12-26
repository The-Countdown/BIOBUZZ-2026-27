// Autonomous Package
package org.firstinspires.ftc.teamcode.opMode.auto;

// Autonomous Imports
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

// Pedro Pathing Imports
import com.pedropathing.follower.*;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.*;
import com.pedropathing.paths.*;
import com.pedropathing.api.Paths;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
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
import org.firstinspires.ftc.teamcode.main.Constants;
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
    int
        pathState = 0,
        START_WAIT_TIME = 500,
        BEFORE_SHOOT_WAIT_TIME = 500,
        SHOOT_WAIT_TIME = BEFORE_SHOOT_WAIT_TIME + Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS,
        INTAKE_WAIT_TIME = 500;


    // Poses
    private Pose
        start = poseFactory.of(63, 7.5, 180),
        startPose = poseFactory.of(59, 9, 180),
        beforeGarden = poseFactory.of(15, 7, 180),
        garden = poseFactory.of(10.5, 7, 180),
        noMoreOverShoot = poseFactory.of(55, 9, 180),
        shootAfterGarden = poseFactory.of(58, 9, 180),
        moveInFrontOfFlower = poseFactory.of(30, 49, -90),
        blockNectar = poseFactory.of(20, 14, 135),
        moveInFrontOfFlowerControl1 = poseFactory.of(19, 11, 0),
        intakeFromFlowerPose = poseFactory.of(16, 50, -180),
        backAwayFromFlower = poseFactory.of(17, 50, -180),
        theProbiscusWillHitFlower = poseFactory.of(30, 50, -180),
        park = poseFactory.of(8, 92, -90),
        parkControl1 = poseFactory.of(22.7174, 80.5398, 0),
        parkControl2 = poseFactory.of(13.2004, 73.4265, 0),
        parkControl3 = poseFactory.of(8.0102, 89.8049, 0);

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

        panelsTelemetry.addData("Status", "Initialized");
        panelsTelemetry.addData("Alliance", Status.alliance);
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
        cancelPath = () -> (noProgression && follower.following() && timeoutTimer.milliseconds() > 1000 && pathTimer.milliseconds() > 500);

        lastDistance = follower.remainingDistance();

        // Log values to Panels and Driver Station
        panelsTelemetry.addData("Turret Target", robotContainer.turret.getTargetPosition());
        panelsTelemetry.addData("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
        panelsTelemetry.addData("Current Path", follower.pathIndex());
        panelsTelemetry.addLine("");
        panelsTelemetry.addData("holding", holding);
        panelsTelemetry.addData("pathTimer", pathTimer);
        panelsTelemetry.addData("timeoutTimer", timeoutTimer);
        panelsTelemetry.addData("pathState", pathState);
        panelsTelemetry.addData("actionRun", actionRun);
        panelsTelemetry.addData("follower State", follower.mode());
        panelsTelemetry.addLine("");
        panelsTelemetry.addData("distDiff", distDiff);
        panelsTelemetry.addData("diff threshold", (2.5 / 1000.0));
        panelsTelemetry.addData("Distance to Endpoint", lastDistance);
        panelsTelemetry.addData("Path Timer", pathTimer.milliseconds());
        panelsTelemetry.addData("No Progress", noProgression);
        panelsTelemetry.addData("Should Cancel", cancelPath.getAsBoolean());
        panelsTelemetry.addLine("");
        panelsTelemetry.addData("X", follower.pose().x());
        panelsTelemetry.addData("Y", follower.pose().y());
        panelsTelemetry.addData("Heading", follower.pose().heading());
        panelsTelemetry.addData("Current Pose", Status.currentPose);
        panelsTelemetry.addData("Goal Pose", Status.goalPose);
        panelsTelemetry.addData("Goal Pose get X", Status.goalPose.getX(DistanceUnit.CM));
        panelsTelemetry.addData("Goal Pose get Y", Status.goalPose.getY(DistanceUnit.CM));
        panelsTelemetry.addData("Current Pose X", Status.currentX);
        panelsTelemetry.addData("Current Pose Y", Status.currentY);
        panelsTelemetry.addData("Current Heading", Status.currentHeading);
        panelsTelemetry.addData("angle to face the goal", robotContainer.turret.angleToFaceGoal);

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
                    
                    follow(startPath(), START_WAIT_TIME);
                }
                break;
            case 1:
                if (holding && !actionRun) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(startToBeforeGarden(), SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 2:
                if (holding && !actionRun) {
                    follow(toGarden(), INTAKE_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 3:
                if (holding && !actionRun) {
                    follow(gardenToShoot(), INTAKE_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 4:
                if (holding && !actionRun) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(shootToFlower(), SHOOT_WAIT_TIME);
                    actionRun = true;
                }
                break;
            case 5:
                if (holding && !actionRun) {
                    delayAction(() -> robotContainer.proboscis.down(), Constants.Tongue.POSITION_CHANGE_MS);
                    follow(intakeFromFlower(), Constants.Tongue.POSITION_CHANGE_MS);
                    actionRun = true;
                }
                break;
            case 6:
                if (holding) {
                    follow(backUpFromFlower(), 0);
                }
                break;
            case 7:
                if (holding && !actionRun) {
                    robotContainer.proboscis.up();
                    follow(flowerToShoot(), Constants.Tongue.POSITION_CHANGE_MS);
                    actionRun = true;
                }
                break;
            case 8:
                if (holding && !actionRun) {
                    delayAction(() -> robotContainer.tongue.tick(), BEFORE_SHOOT_WAIT_TIME);
                    follow(park(), SHOOT_WAIT_TIME);
                    actionRun = true;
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
}