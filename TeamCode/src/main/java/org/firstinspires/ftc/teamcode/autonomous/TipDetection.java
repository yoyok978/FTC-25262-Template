package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;

import java.util.Collections;


@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance

    private DriveTrain driveTrain;
    private VisionSubsystem visionSubsystem;
    private Field.HiveSideUp positionedSide;

    public static Pose startingPose = new Pose(8, 104, 0);


    @Override
    public void initialize() {
        super.reset();

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        visionSubsystem = new VisionSubsystem(hardwareMap, joinedTelemetry, telemetry);
        driveTrain = new DriveTrain(hardwareMap, startingPose, joinedTelemetry);
        positionedSide = null;

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();
    }

    @Override
    public void preRun() {
        // TODO: implement a command for the shooter
        Command shootCommand = new InstantCommand(() -> System.out.println("SHOOTINGGG"));

        // Build the path from the current pose each time the hive changes sides.
        Command reposition = new DeferredCommand(() -> {
            Field.HiveSideUp targetSide = Field.lastKnownHiveSideUp;
            return driveTrain.driveToShoot().andThen(
                    new InstantCommand(() -> positionedSide = targetSide)
            );
        }, Collections.singletonList(driveTrain));

        // The first pass drives to the initial side. Later passes use the latest vision result.
        Command shootOrDrive = new ConditionalCommand(
                shootCommand,
                reposition,
                () -> positionedSide == Field.lastKnownHiveSideUp
        );

        schedule(new RepeatCommand(new SequentialCommandGroup(
                shootOrDrive,
                visionSubsystem.updatedHiveTippedSide()
        )));
    }


    @Override
    public void run() {
        // Must call super.run() so the CommandScheduler executes scheduled commands
        super.run();

        joinedTelemetry.addData("Tipped side", Field.lastKnownHiveSideUp);
        joinedTelemetry.addData("Positioned side", positionedSide == null ? "None" : positionedSide.name());
        joinedTelemetry.update();
    }
}
