package org.firstinspires.ftc.teamcode.opmodes;


import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;


@Configurable
@TeleOp(name = "ShooterTuner", group = "TeleOp")
public class ShooterTuner extends CommandOpMode {


    private JoinedTelemetry joinedTelemetry;

    public static double speed = 800;

    Shooter shooter;

    @Override
    public void initialize() {
        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        shooter = new Shooter(hardwareMap);

        // --- 2. INITIALIZE GAMEPADS ---
        GamepadEx operator = new GamepadEx(gamepad1);

        //Put your bindings here:
        // example: operator.getGamepadButton(GamepadKeys.Button.Y).toggleWhenPressed(robotCommands.stopShot(),shooter.spinUpCommand(SHOOTER_SPEED));
        operator.getGamepadButton(GamepadKeys.Button.X).whenHeld(shooter.spinUpCommand(speed)).whenReleased(shooter.stopCommand());



    }

    @Override
    public void run() {
        super.run(); // Executes Command Scheduler

        shooter.debugTelemetry(joinedTelemetry);
        // Telemetry
        joinedTelemetry.update();
    }
}