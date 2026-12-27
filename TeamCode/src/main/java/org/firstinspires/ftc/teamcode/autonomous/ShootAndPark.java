package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.RobotCommands;
import org.firstinspires.ftc.teamcode.subsystems.conv.Conv;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

@Configurable
@Autonomous(name = "Parking", group = "Auto", preselectTeleOp = "Primary TeleOp")
public class ShootAndPark extends RobotCommandOpMode {
    private final Pose startingPose = new Pose(0, 0, 0);
    private final Pose shootingPose = new Pose(0, 0, 0);
    private final Pose parkingPose = new Pose(6.7, 115);
    private final JoinedTelemetry telemetry = new JoinedTelemetry();
    private final DriveTrain driveSubsystem = new DriveTrain(hardwareMap, startingPose, telemetry);
    private final RobotCommands robotCommands = new RobotCommands(new Shooter(hardwareMap), new Intake(hardwareMap), new Conv(hardwareMap));

    @Override
    public void initialize() {
        Command mainCommand = Commands.sequence(
                driveSubsystem.driveTo(Field.getPointFromSide(Field.lastKnownHiveSideUp)),
                robotCommands.shoot(),
                driveSubsystem.driveTo(parkingPose)
        );

        schedule(mainCommand);
    }

    @Override
    public void run() {
        super.run();
    }
}
