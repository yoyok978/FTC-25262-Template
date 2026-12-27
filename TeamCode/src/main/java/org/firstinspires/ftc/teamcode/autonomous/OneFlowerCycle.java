package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.RobotCommands;
import org.firstinspires.ftc.teamcode.subsystems.conv.Conv;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;


@Configurable
@Autonomous(name = "OneFlowerCycle", group = "Auto", preselectTeleOp = "Primary TeleOp")
public class OneFlowerCycle extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance
    Intake intake;
    Shooter shooter;
    Conv conv;
    DriveTrain driveTrain;



    @Override
    public void initialize() {
        super.reset();

        AutoPaths autoPaths = new AutoPaths();

        // --- 1. INITIALIZE HARDWARE & SUBSYSTEMS ---

        driveTrain = new DriveTrain(hardwareMap, autoPaths.start, joinedTelemetry);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        conv  = new Conv(hardwareMap);

        RobotCommands robotCommands = new RobotCommands(shooter, intake, conv);

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();


        Command fullAutoRoutine = new SequentialCommandGroup(
            robotCommands.shoot(800), // Placeholder value
            driveTrain.drivePath(autoPaths.preflowerPath()),
            intake.intakeFlower(),
            driveTrain.drivePath(autoPaths.flowerPath()),
            new WaitCommand(300),
            driveTrain.drivePath(autoPaths.reverseFlowerPath()),
            new ParallelCommandGroup(
                    driveTrain.drivePath(autoPaths.shootingPath()),
                    intake.stopAndRetractIntake()
            ),
            robotCommands.shoot(700), // Placeholder value should be a bit smaller then previous
            driveTrain.drivePath(autoPaths.parkingPath())
        );

        schedule(fullAutoRoutine);

    }

    @Override
    public void run() {

        // Must call super.run() so the CommandScheduler executes scheduled commands
        super.run();
        joinedTelemetry.update();

    }

    public static class AutoPaths {

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(58, 10, 90);
        private final Pose preflowerStopPose = poseFactory.of(22, 46.5, 180);
        private final Pose flowerPickupPose = poseFactory.of(16, 46.5, 180);
        private final Pose shootPose = poseFactory.of(55.6677, 125.8846, 270);
        private final Pose shootControlPose = poseFactory.of(25.5811, 115.7328, 0);
        private final Pose parkingSpot = poseFactory.of(12, 116, 0);

        public Path preflowerPath() {
            return Paths.line(start, preflowerStopPose).linear(start, preflowerStopPose);
        }

        public Path flowerPath() {
            return Paths.line(preflowerStopPose, flowerPickupPose).constant(flowerPickupPose);
        }

        public Path reverseFlowerPath() {
            return Paths.line(flowerPickupPose, preflowerStopPose).reverseTangent();
        }

        public Path shootingPath() {
            return Paths.curve(preflowerStopPose, shootControlPose, shootPose).linear(preflowerStopPose, shootPose);
        }

        public Path parkingPath() {
            return Paths.line(shootPose, parkingSpot).linear(shootPose, parkingSpot);
        }
    }



}