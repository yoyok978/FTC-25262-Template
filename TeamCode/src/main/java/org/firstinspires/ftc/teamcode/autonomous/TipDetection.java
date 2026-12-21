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


@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance

    private DriveTrain driveTrain;
    private VisionSubsystem visionSubsystem;
    private Field.HiveSideUp lastSideUp;

    public static Pose startingPose = new Pose(8, 104, 0);


    @Override
    public void initialize() {
        super.reset();

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        visionSubsystem = new VisionSubsystem(hardwareMap, joinedTelemetry);
        driveTrain = new DriveTrain(hardwareMap, startingPose, joinedTelemetry);


        // TODO: implement a command for the shooter
        Command shootCommand = new InstantCommand(() -> {
            joinedTelemetry.addData("ARAD", "Shooting");
            joinedTelemetry.addData("Tipped side", Field.lastKnownHiveSideUp);
            joinedTelemetry.addData("last side", lastSideUp);
            joinedTelemetry.update();
            Field.tipBasket(); // TODO: Remove
        });

        lastSideUp = Field.lastKnownHiveSideUp;


        Command hiveRoutine = new SequentialCommandGroup(
                driveTrain.driveToShoot(),
                visionSubsystem.updatedHiveTippedSide()
        );

        Command shootRoutine = new ConditionalCommand(
                shootCommand,
                hiveRoutine,
                () -> lastSideUp == Field.lastKnownHiveSideUp
        );

        Command fullAutoRoutine = Commands.sequence(
                new RepeatCommand(shootRoutine)
        );
        joinedTelemetry.addData("Status", "Scheduling");
        joinedTelemetry.update();

        schedule(fullAutoRoutine);

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();

    }


    @Override
    public void run() {
        // Must call super.run() so the CommandScheduler executes scheduled commands
        super.run();

        joinedTelemetry.addData("Tipped side", Field.lastKnownHiveSideUp);
        joinedTelemetry.addData("last side", lastSideUp);
        joinedTelemetry.update();
    }
}