package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrainOld;

import java.util.Collections;


@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {

    private JoinedTelemetry joinedTelemetry; // Panels Telemetry instance

    private DriveTrainOld driveTrain;
    private VisionSubsystem visionSubsystem;
    private Shooter shooterSubsystem;
    private Field.HiveSideUp positionedSide;

    public static Pose startingPose = new Pose(8, 104, 0);


    @Override
    public void initialize() {
        super.reset();

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        visionSubsystem = new VisionSubsystem(hardwareMap, joinedTelemetry, telemetry);
        visionSubsystem.setAlliance(Field.alliance);
        shooterSubsystem = new Shooter(hardwareMap);
        driveTrain = new DriveTrainOld(hardwareMap, startingPose, joinedTelemetry);
        positionedSide = null;

        joinedTelemetry.addData("Status", "Initialized");
        joinedTelemetry.update();
    }

    @Override
    public void preRun() {
        Command shootCommand = shooterSubsystem::unloadShooterCommand;

        // Build the path from the current pose each time the hive changes sides.
        Command reposition = new DeferredCommand(() -> {
            Field.HiveSideUp targetSide = Field.lastKnownHiveSideUp;
            return driveTrain.driveToShoot().andThen(
                    new InstantCommand(() -> positionedSide = targetSide)
            );
        }, Collections.singletonList(driveTrain));

        // Shooting once must not restart detection or erase a partially observed tip.
        Command watchForTip = new ParallelDeadlineGroup(
                //visionSubsystem.updatedHiveTippedSide(),
                new SequentialCommandGroup(
                        /* Commented out because no limelight
                        new WaitCommand(10_000),
                        new WaitUntilCommand(visionSubsystem::hasShootingTarget),
                        */
                        shootCommand
                )
        );

        schedule(new RepeatCommand(new SequentialCommandGroup(reposition, watchForTip)));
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
