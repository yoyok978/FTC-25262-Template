package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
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
        return new WaitCommand(3600).deadlineWith(manualShoot(vel)).andThen(stopShot());
    }

    public Command manualShoot(int vel) {
        // Stop the whole shot if either motor trips, including during spin-up.
        Command shooterRun = new StartEndCommand(() -> shooter.setVelocity(vel), shooter::stop, shooter);
        Command feed = new StartEndCommand(intake::spinUp, intake::stopMotor, intake)
                .alongWith(conv.loadCommand());
        return new WaitUntilCommand(() -> shooter.isOverCurrent() || intake.isOverCurrent())
                .deadlineWith(shooterRun, new WaitCommand(100).andThen(feed));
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
