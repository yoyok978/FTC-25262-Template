package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.Command;

import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import org.firstinspires.ftc.teamcode.subsystems.conv.Conv;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

public class RobotCommands {
    private final Shooter shooter;
    private final Intake intake;
    private final Conv conv;

    public RobotCommands(Shooter shooter, Intake intake, Conv conv) {
        this.shooter = shooter;
        this.intake = intake;
        this.conv = conv;
    }

    public Command shoot() {
        return shoot(794);
    }

    public Command shoot(int vel) {

        return new ParallelDeadlineGroup(
                    new WaitCommand(3600), // Deadline: 0.1s initial wait + 3.5s shoot duration
                    shooter.spinUpCommand(vel),
                    new SequentialCommandGroup(
                            new WaitCommand(100), // Wait 0.1s before feeding
                            intake.spinUpCommand(),
                            conv.loadCommand()
                    )
            ).andThen(stopShot()); // Explicitly stopMotor everything once the deadline is reached
    }

    public Command manualShoot(int vel){
        return new ParallelCommandGroup(
                shooter.spinUpCommand(vel),
                new SequentialCommandGroup(
                        new WaitCommand(100), // Wait 0.1s before feeding
                        intake.spinUpCommand(),
                        conv.loadCommand()
                )
        ).andThen(stopShot());
    }

    public Command stopShot() {
        // InstantCommands fire exactly once to zero out the hardware
        return new ParallelCommandGroup(
                intake.stopCommand(),
                shooter.stopCommand(),
                conv.stopCommand()
        );
    }

}
