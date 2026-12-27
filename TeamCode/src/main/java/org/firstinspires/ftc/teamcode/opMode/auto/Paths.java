//// Autonomous Package
//package org.firstinspires.ftc.teamcode.opMode.auto;
//
//// Autonomous Imports
//
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.api.Paths.through;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.bylazar.configurables.annotations.Configurable;
//import com.bylazar.telemetry.PanelsTelemetry;
//import com.bylazar.telemetry.TelemetryManager;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.main.Constants;
//import org.firstinspires.ftc.teamcode.main.RobotContainer;
//import org.firstinspires.ftc.teamcode.main.Status;
//import org.firstinspires.ftc.teamcode.pedroPathing.PedroPathingConstants;
//
//// Pedro Pathing Imports
//// Panels Imports
//// Our Imports
//
//@Autonomous
//@Configurable // Allows you to configure in panels
//public class Paths extends OpMode {
//
//    // Objects that need initialising
//        private Follower follower;
//        private TelemetryManager panelsTelemetry; // Panels Telemetry instance
//        private final PoseFactory poseFactory = PoseFactory.degrees(); // Makes the creation of poses easier
//        private RobotContainer robotContainer; // Robot container sets up all necessary hardware and software so that it can be immediately used in any code across the codebase without having to set it up in every file
//
//    // File Variables
//        boolean holding = false;
//        ElapsedTime pathTimer = new ElapsedTime();
//        int pathNumber = 1;
//
//    // Poses
//private Pose
//    start = poseFactory.of(38, 7, 180),
//    startPose = poseFactory.of(40, 9, 180),
//    beforeGarden = poseFactory.of(20, 7, 180),
//    garden = poseFactory.of(10.5, 7, 180),
//    shootAfterGarden = poseFactory.of(30, 9, 180),
//    shootAfterGardenControl1 = poseFactory.of(30, 127.25, 90),
//    noHitHiveOnWayFromSideFlowerToShootingWithTheSideWithTheGarden = poseFactory.of(40, 9, 180),
//    noHitHiveOnWayFromSideFlowerToShootingWithTheSideWithTheGardenControl1 = poseFactory.of(23, 23, 0),
//    moveInFrontOfSideFlower = poseFactory.of(30, 47, -90),
//    moveInFrontOfSideFlowerControl1 = poseFactory.of(20, 126, 0),
//    intakeFromSideFlower = poseFactory.of(16, 48, -180),
//    backAwayFromSideFlower = poseFactory.of(16.5, 48, -180),
//    probiscusWillNotHitTheSideFlower = poseFactory.of(30, 50, -180),
//    goToTheTopFlower = poseFactory.of(49, 126, 90),
//    goToTheTopFlowerControl1 = poseFactory.of(30, 127.25, 90),
//    goToTheTopFlowerControl2 = poseFactory.of(20, 127.25, 90),
//    probiscisDoesNotHitFlower2 = poseFactory.of(49, 118, 90),
//    goToTheTopFlower = poseFactory.of(50, 127.25, 90),
//    intakeFromTheTopFlower = poseFactory.of(50, 126.5, 90),
//    backUpFromTheTopFlowerFlower = poseFactory.of(50, 125, 90),
//    backUpFromTheTopFlowerFlowerControl1 = poseFactory.of(18, 125.24, 180),
//    putTheProbiscusUpInFrontOftheTOpFlower = poseFactory.of(50, 116, 90),
//    grabTheBallsForAThreeTip = poseFactory.of(30, 71, 180),
//    threeTipControl1 = poseFactory.of(30, 71, 0),
//    lineUpToGrabBallsForThreeTip = poseFactory.of(10, 71, 180),
//    almostPark = poseFactory.of(13, 118, 90),
//    parkCenter = poseFactory.of(12, 120, 90),
//    parkWall = poseFactory.of(12, 90, 90),
//    startParkSide = poseFactory.of(35.3, 133, -90),
//    startHiveSide = poseFactory.of(63, 7.5, 180),
//    startForPushZaRobot = poseFactory.of(10.5, 52, -90);
//
//    // Action Creation
//
//    // Path methods
//        private Path lineExample() {
//            // Starts at one point and goes to the next in a straight line
//            return line(startPose, startToScore).constant(startPose); // .constant means the heading will stay constant the whole time
//        }
//        private Path throughExample() {
//            // Starts at one point and will pass through all the points on the path
//            return through(startToScore, park, startPose).linear(startToScore, startPose); // .linear will make a linear interpolation of the two headings given to smoothly change throughout the path
//        }
//        private Path curveExample(){
//            // Starts at one point and will travel to the final point curving towards all points in between
//            return curve(startPose, startToScore, park).tangent(); // .tangent will make the robot follow the heading of the path that it is taking and ignore the headings of the points
//        }
//
//
//
//    @Override
//    public void init() { // runs when the init is pressed on the driver station
//        try { // this prevents it from crashing because of an issue with robot container
//            robotContainer = new RobotContainer(this);
//        } catch (InterruptedException e) {
//            throw new RuntimeException(e);
//        }
//
//        robotContainer.init();
//
//        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // creates a new instance of panels
//        Scheduler.reset(); // resets the command scheduler for the ivy follower
//
//        follower = PedroPathingConstants.create(hardwareMap);
//        follower.setPose(startPose); // Sets the starting pose for the robot
//        follower.update();
//
//        panelsTelemetry.debug("Status", "Initialized");
//        panelsTelemetry.debug("Alliance", Status.alliance);
//        panelsTelemetry.update(telemetry);
//    }
//
//    @Override
//    public void start() { // Runs when the start button is pressed on the driver station
//        robotContainer.start(this, false);
//    }
//
//    @Override
//    public void loop() { // Runs constantly while the opmode is active
//        follower.update(); // Updates that pathing follower to make the robot move in auto
//        Scheduler.execute(); // Checks which command should be running right now in the list of your commands that you configured in the start function
//
//        robotContainer.update(Constants.System.OPMODE.AUTO); // This will update all subsystems of the robot that need functions running in loop such as tracking the goal
//
//        if (Math.abs(follower.tangentialVelocity()) < PedroPathingConstants.foresightConfig.velocityConstraint.get() && follower.distanceToEndpoint() < 4) {
//
//        }
//
//        // Log values to Panels and Driver Station
//        panelsTelemetry.debug("Turret Target", robotContainer.turret.getTargetPosition());
//        panelsTelemetry.debug("Turret Target Degrees", robotContainer.turret.getTargetPositionDegrees());
//        panelsTelemetry.debug("Path Timer", pathTimer.milliseconds());
//        panelsTelemetry.debug("Holding", holding);
//        panelsTelemetry.debug("Path Number", pathNumber);
//        panelsTelemetry.debug("X", follower.pose().x());
//        panelsTelemetry.debug("Y", follower.pose().y());
//        panelsTelemetry.debug("Heading", follower.pose().heading());
//        panelsTelemetry.debug("Current Pose", Status.currentPose);
//
//        panelsTelemetry.addData("Follower Mode", follower.mode());
//        panelsTelemetry.update(telemetry);
//    }
//    @Override
//    public void stop() {
//        blackboard.put("Robot Pose", Status.currentPose);
//    }
//}
