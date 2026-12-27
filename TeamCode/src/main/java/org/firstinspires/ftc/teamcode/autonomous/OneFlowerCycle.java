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
            driveTrain.drivePath(autoPaths.path1()),
                intake.intakeFlower(),
                driveTrain.drivePath(autoPaths.path2()),
                new WaitCommand(300),
                driveTrain.drivePath(autoPaths.path3()),
                new ParallelCommandGroup(
                        driveTrain.drivePath(autoPaths.path4()),
                        intake.stopAndRetractIntake()
                ),
                robotCommands.shoot(700), // Placeholder value should be a bit smaller then previous
                driveTrain.drivePath(autoPaths.path5())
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
        private final Pose path1 = poseFactory.of(22, 46.5, 180);
        private final Pose point2 = poseFactory.of(16, 46.5, 180);
        private final Pose point3 = poseFactory.of(22, 46.5, 180);
        private final Pose point4Start = poseFactory.of(22, 46.5, 180);
        private final Pose point4 = poseFactory.of(55.6677, 125.8846, 270);
        private final Pose point4Control1 = poseFactory.of(25.5811, 115.7328, 0);
        private final Pose point5Start = poseFactory.of(55.6677, 125.8846, 270);
        private final Pose point5 = poseFactory.of(12, 116, 0);

        public Path path1() {
            return Paths.line(start, path1).linear(start, path1);
        }

        public Path path2() {
            return Paths.line(path1, point2).constant(point2);
        }

        public Path path3() {
            return Paths.line(point2, point3).reverseTangent();
        }

        public Path path4() {
            return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
        }

        public Path path5() {
            return Paths.line(point5Start, point5).linear(point5Start, point5);
        }
    }



}