package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.RobotCommands;
import org.firstinspires.ftc.teamcode.subsystems.conv.Conv;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

@Configurable
@Autonomous(name = "Start Down", group = "Auto", preselectTeleOp = "Primary TeleOp")
public class StartDownAuto extends RobotCommandOpMode {

    JoinedTelemetry joinedTelemetry;
    DriveTrain driveTrain;
    Intake intake;
    Shooter shooter;
    Conv conv;

    @Override
    public void initialize() {
        reset();
        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());


        AutoPaths autoPaths = new AutoPaths();


        driveTrain = new DriveTrain(hardwareMap, autoPaths.start, joinedTelemetry);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        conv  = new Conv(hardwareMap);

        RobotCommands robotCommands = new RobotCommands(shooter, intake, conv);


        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();


        Command mainCommand = Commands.sequence(
                new WaitCommand(5000),
                robotCommands.shoot(800), // Placeholder
                driveTrain.drivePath(autoPaths.preFlowerPath()),
                new ParallelDeadlineGroup(
                        new SequentialCommandGroup(
                                driveTrain.drivePath(autoPaths.flowerPath()),
                                new WaitCommand(300)
                        ),
                        intake.intakeFlower()
                ),

                driveTrain.drivePath(autoPaths.reverseFlowerPath()),

                new ParallelDeadlineGroup(
                        driveTrain.drivePath(autoPaths.reverseToShootPath()),
                        intake.stopAndRetractIntake()
                ),

                robotCommands.shoot(700), // Placeholder value should be a bit smaller then previous

                driveTrain.drivePath(autoPaths.parking())
        );

        schedule(mainCommand);
    }

    @Override
    public void run() {
        super.run();
    }

    public static class AutoPaths {

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(60, 132, 270);
        private final Pose preFlowerPose = poseFactory.of(46.75, 118.75, 90);
        private final Pose preFlowerControl = poseFactory.of(60.75, 109.75, 0);
        private final Pose flowerPose = poseFactory.of(46.75, 125.75, 90);
        private final Pose parking = poseFactory.of(14, 117, 0);
        private final Pose parkingControl = poseFactory.of(65.75, 111.75, 0);

        public Path preFlowerPath() {
            return Paths.curve(start, preFlowerControl, preFlowerPose).linear(start, preFlowerPose);
        }

        public Path flowerPath() {
            return Paths.line(preFlowerPose, flowerPose).constant(flowerPose);
        }

        public Path reverseFlowerPath() {
            return Paths.line(flowerPose, preFlowerPose).constant(preFlowerPose);
        }

        public Path reverseToShootPath() {
            return Paths.curve(preFlowerPose, preFlowerControl, start).linear(preFlowerPose, start);
        }

        public Path parking() {
            return Paths.curve(start, parkingControl, parking).linear(start, parking);
        }
    }
}
