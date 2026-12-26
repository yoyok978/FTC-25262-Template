package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.Subsystem;
import java.util.function.BooleanSupplier;

/** Motor actions release outputs on normal completion, cancellation, and faults. */
public final class MotorCommands {
    private MotorCommands() { }

    public static Command createInitOnly(Runnable action, Runnable stop, BooleanSupplier finished,
                                         Subsystem... requirements) {
        return new FunctionalCommand(action, () -> {}, interrupted -> stop.run(), finished, requirements);
    }
}
