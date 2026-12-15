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
public class ThreeTipLess extends OpMode {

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
    // ((-33.7 / 2.54) + 72, (156 / 2.54) + 72, 90)
    //(60.1144, 133.2212, 90)
    private Pose start = poseFactory.of(58.73, 133.4, 90);
    private Pose goShoot = poseFactory.of(45.0401, 124.3704, 90);
    private Pose goShootControl1 = poseFactory.of(61.3841, 113.9706, 0);
    private Pose goIntoTopFlower = poseFactory.of(49.7, 128, 90);
    private Pose jiggleTheTopFlower = poseFactory.of(48.7, 127, 90);
    private Pose backUpFromTheTopFlower = poseFactory.of(48.7, 125, 90);
    private Pose putTheProbiscusUp = poseFactory.of(48.7, 120, 90);
    private Pose park = poseFactory.of(11.7, 120, 90);

    public Path initallyShoot() {
        return Paths.curve(start, goShootControl1, goShoot).constant(goShoot.heading());
    }

    public Path goIntoFlower() {
        return Paths.line(goShoot, goIntoTopFlower).constant(goIntoTopFlower.heading());
    }

    public Path jiggleOut() {
        return Paths.line(goIntoTopFlower, jiggleTheTopFlower).constant(jiggleTheTopFlower.heading());
    }

    public Path backIn() {
        return Paths.line(jiggleTheTopFlower, goIntoTopFlower).constant(goIntoTopFlower.heading());
    }

    public Path outFlower() {
        return Paths.line(jiggleTheTopFlower, backUpFromTheTopFlower).constant(backUpFromTheTopFlower.heading());
    }

    public Path putProbiscusUp() {
        return Paths.line(backUpFromTheTopFlower, putTheProbiscusUp).constant(putTheProbiscusUp.heading());
    }

    public Path getOutOfWay() {
        return Paths.line(putTheProbiscusUp, park).constant(park.heading());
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
                startSequence(),
                waitMs(6000),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(250),
                proboscisDown(),
                waitMs(50),
                follow(follower, initallyShoot()),
                waitMs(50),
                follow(follower, goIntoFlower()),
                waitMs(1000),
                follow(follower, jiggleOut()),
                follow(follower, backIn()),
                follow(follower, jiggleOut()),
                follow(follower, backIn()),
                waitMs(500),
                follow(follower, jiggleOut()),
                follow(follower, outFlower()),
                waitMs(500),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                follow(follower, outFlower()),
                waitMs(20),
                follow(follower, putProbiscusUp()),
                waitMs(250),
                proboscisUp(),
                waitMs(50),
                follow(follower, getOutOfWay()),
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
        goShoot = HelperFunctions.scalePose(goShoot, start);
        goShootControl1 = HelperFunctions.scalePose(goShootControl1, start);
        goIntoTopFlower = HelperFunctions.scalePose(goIntoTopFlower, start);
        jiggleTheTopFlower = HelperFunctions.scalePose(jiggleTheTopFlower, start);
        backUpFromTheTopFlower = HelperFunctions.scalePose(backUpFromTheTopFlower, start);
        putTheProbiscusUp = HelperFunctions.scalePose(putTheProbiscusUp, start);
        park = HelperFunctions.scalePose(park, start);

        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            goShoot = HelperFunctions.mirrorPoseAboutOrigin(goShoot);
            goShootControl1 = HelperFunctions.mirrorPoseAboutOrigin(goShootControl1);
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
        blackboard.put("Robot Pose", new Pose2D(DistanceUnit.INCH, (follower.pose().x() - 72) / Constants.System.AUTO_X_SCALER, (follower.pose().y() - 72) / Constants.System.AUTO_Y_SCALER, AngleUnit.DEGREES, -HelperFunctions.normalizeAngle(Math.toDegrees(follower.pose().heading()) + 90)));
    }
}