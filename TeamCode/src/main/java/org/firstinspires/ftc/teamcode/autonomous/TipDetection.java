package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionSubsystem;

import java.util.Arrays;

/** Finds a confirmed shooting position and runs one pollen cycle at START. */
@Configurable
@Autonomous(name = "TipDetection", group = "Auto")
public class TipDetection extends RobotCommandOpMode {
    public static Pose startingPose = new Pose(8, 104, 0); // Initial position in inches and heading in radians.
    public static boolean CONTINUOUS_SEARCH = true;       // Keep searching if both ends of the hive look empty.

    private JoinedTelemetry joinedTelemetry; // Sends status to the Driver Station and Panels.
    private DriveTrain driveTrain;           // Plans and follows paths to the shooting positions.
    private VisionSubsystem visionSubsystem; // Checks the hive while the robot is parked.
    private boolean continuousSearch;        // Search policy copied from Panels at START.

    /** Resets the scheduler and sets up telemetry, alliance filtering and the drivetrain. */
    @Override
    public void initialize() {
        super.reset();
        Field.robotSide = Field.HiveSide.TRANSITION;
        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        visionSubsystem = new VisionSubsystem(hardwareMap, joinedTelemetry, telemetry);
        visionSubsystem.setAlliance(Field.alliance);
        driveTrain = new DriveTrain(hardwareMap, startingPose, joinedTelemetry);
        reportSides();
    }

    /** Locks in the search policy and schedules a single cycle when START is pressed. */
    @Override
    public void preRun() {
        continuousSearch = CONTINUOUS_SEARCH;
        schedule(pollenCycle());
    }

    /** One cycle per schedule. Only the search for the right position repeats. */
    public Command pollenCycle() {
        return new SequentialCommandGroup(moveToShoot(), shootOnce(), pickupPollen());
    }

    /** Stop at a confirmed shooting position without firing. */
    public Command moveToShoot() {
        // Create a fresh check for each search, then reuse it to remember which ends were checked.
        return new DeferredCommand(() -> {
            VisionSubsystem.HiveCheck check = visionSubsystem.checkHive(continuousSearch);
            // Check only after arrival. READY ends the search, while SWITCH_SIDE starts another drive.
            return new RepeatCommand(new SequentialCommandGroup(driveTrain.driveToShoot(), check), check::isReady);
        }, Arrays.asList(driveTrain, visionSubsystem));
    }

    /** Placeholder for the shooter command. Positioning is handled separately. */
    public Command shootOnce() {
        return Commands.none();
    }

    /** Placeholder for the pollen collection command. */
    public Command pickupPollen() {
        return Commands.none();
    }

    /** Advances the command scheduler, then reports the target and the side actually reached. */
    @Override
    public void run() {
        super.run();
        joinedTelemetry.addData("Continuous search", continuousSearch);
        reportSides();
    }

    /** Display the live field state without adding steps to the command sequence. */
    private void reportSides() {
        joinedTelemetry.addData("Hive side up", Field.lastKnownHiveSideUp);
        joinedTelemetry.addData("Robot side", Field.robotSide);
        joinedTelemetry.update();
    }
}
