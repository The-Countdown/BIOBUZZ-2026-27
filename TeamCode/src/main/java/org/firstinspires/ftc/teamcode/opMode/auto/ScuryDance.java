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
public class ScuryDance extends OpMode {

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
    private Pose start = poseFactory.of(60.1144, 133.2212, 90);
    private Pose scury = poseFactory.of(58.15, 30, 90);
    private Pose dance = poseFactory.of(58.15, 31, -90);
    private Pose parkControl1 = poseFactory.of(9.2, 54.08, -90);
    private Pose park = poseFactory.of(10, 96.76, -90);

    public Path scury() {
        return Paths.line(start, scury).constant(scury.heading());
    }

    public Path dance1() {
        return Paths.line(scury, dance).constant(dance.heading());
    }

    public Path dance2() {
        return Paths.line(dance, scury).constant(dance.heading());
    }

    public Path park() {
        return Paths.curve(scury, parkControl1, park).constant(park.heading());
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
                waitMs(8000),
                shoot(),
                waitMs(Constants.Flywheel.SHOOT_MS + Constants.Tongue.POSITION_CHANGE_MS),
                waitMs(50),
                stopSequence(),
                follow(follower, scury()),
                waitMs(50),
                follow(follower, dance1()),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                follow(follower, dance2()),
                follow(follower, dance1()),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                waitMs(250),
                proboscisUp(),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                follow(follower, dance1()),
                follow(follower, dance2()),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                follow(follower, dance1()),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                waitMs(250),
                proboscisDown(),
                waitMs(250),
                proboscisUp(),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                follow(follower, dance2()),
                follow(follower, dance1()),
                waitMs(250),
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
        scury = HelperFunctions.scalePose(scury, start);
        parkControl1 = HelperFunctions.scalePose(parkControl1, start);
        dance = HelperFunctions.scalePose(dance, start);
        park = HelperFunctions.scalePose(park, start);

        if (Status.alliance == Constants.Game.ALLIANCE.BLUE) {
            start = HelperFunctions.mirrorPoseAboutOrigin(start);
            scury = HelperFunctions.mirrorPoseAboutOrigin(scury);
            parkControl1 = HelperFunctions.mirrorPoseAboutOrigin(parkControl1);
            dance = HelperFunctions.mirrorPoseAboutOrigin(dance);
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