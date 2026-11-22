package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;


@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance

    private DriveTrain driveTrain;
    private VisionSubsystem visionSubsystem;

    public static Pose startingPose = Pose.zero();


    @Override
    public void initialize() {
        super.reset();


        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        visionSubsystem = new VisionSubsystem(hardwareMap, VisionSubsystem.Pipeline.APRILTAG);
        driveTrain = new DriveTrain(hardwareMap, startingPose, joinedTelemetry);





        Command shootRoutine = new SequentialCommandGroup(
                visionSubsystem.updatedHiveTippedSide(),
                driveTrain.driveToShoot());

        Command fullAutoRoutine = Commands.sequence(
                new RepeatCommand(shootRoutine)
        );

        schedule(fullAutoRoutine);

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();

    }


    @Override
    public void run() {
        // Must call super.run() so the CommandScheduler executes scheduled commands
        super.run();


        //Telemetry
        joinedTelemetry.update();

    }


}