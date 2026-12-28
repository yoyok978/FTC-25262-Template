package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;

@Configurable
@Autonomous(name = "Parking Auto", group = "Auto", preselectTeleOp = "Primary TeleOp")
public class ParkingAuto extends RobotCommandOpMode {
    private final Pose startingPose = new Pose(9, 70, 0);
    private final JoinedTelemetry telemetry = new JoinedTelemetry();

    @Override
    public void initialize() {
        reset();
        DriveTrain driveSubsystem = new DriveTrain(hardwareMap, startingPose, telemetry);
        schedule(driveSubsystem.driveTo(Field.parkingPose));
    }

    @Override
    public void run() {
        super.run();
    }
}
