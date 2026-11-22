package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;


@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance
    private Follower follower;

    private AprilTagProcessor aprilTagDetector;
    private VisionPortal visionPortal;

    public static char teamColor = 'R';
    public static Pose startPose = new Pose(0, 0, 0);
    public static Pose basketShootPoseConfig = new Pose(58, 24, 90);
    private static Pose basketShootPose;

    public static Pose[] safePosesThrough = {new Pose(24, 24), new Pose(24, 117.5)};
    private Path safePath;


    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();


    @Override
    public void initialize() {
        super.reset();


        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        // If Blue - rotate 180 deg around center so poses stay the same
        if (teamColor == 'B')
            POSE_FACTORY.mirrorAroundPoint(70.75, 70.75);

        basketShootPose = POSE_FACTORY.of(basketShootPoseConfig.x(), basketShootPoseConfig.y(), basketShootPoseConfig.heading());


        safePath = Paths.through(safePosesThrough);

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();


        Command driveToShootInit = new FollowPathCommand(follower, Paths.line(follower.pose(), basketShootPose));

        Command fullAutoRoutine = Commands.sequence(
                driveToShootInit
        );

        schedule(fullAutoRoutine);

    }


    @Override
    public void run() {
        // Update Pedro Pathing localization and drive motors every loop
        follower.update();

        // Must call super.run() so the CommandScheduler executes scheduled commands
        super.run();


        //Telemetry
        joinedTelemetry.addData("X", follower.pose().x());
        joinedTelemetry.addData("Y", follower.pose().y());
        joinedTelemetry.addData("Heading", follower.pose().heading());
        joinedTelemetry.update();

    }

    private Command driveToShootSafely() {
        Path toSafePath = Paths.line(follower.pose(), safePosesThrough[0]);
        Path toShootPath = Paths.line(safePosesThrough[1], basketShootPose);

        return new FollowPathCommand(follower, Paths.path(toSafePath, safePath, toShootPath));
    }



}