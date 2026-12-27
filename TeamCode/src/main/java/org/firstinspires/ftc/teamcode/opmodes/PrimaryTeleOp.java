package org.firstinspires.ftc.teamcode.opmodes;


import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;


import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.RobotCommands;
import org.firstinspires.ftc.teamcode.subsystems.conv.Conv;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;

import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

import java.util.function.DoubleSupplier;

@Configurable
@TeleOp(name = "Primary TeleOp",group = "TeleOp")
public class PrimaryTeleOp extends RobotCommandOpMode {

    public static boolean FIELD_CENTRIC = true; // Toggle this from Dashboard to switch modes
    public static int SHOOTER_SPEED = 794;

    private DriveTrain driveSubsystem;
    Shooter shooter;
    // State toggles
    private JoinedTelemetry joinedTelemetry;

    @Override
    public void initialize() {
        reset();
        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        // --- 1. INITIALIZE HARDWARE & SUBSYSTEMS ---
        Pose startingPose = Field.robotPose;

        driveSubsystem = new DriveTrain(hardwareMap, startingPose, joinedTelemetry);
        Intake intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        Conv conv  = new Conv(hardwareMap);

        RobotCommands robotCommands = new RobotCommands(shooter, intake, conv);



        // --- 2. INITIALIZE GAMEPADS ---
        GamepadEx driver = new GamepadEx(gamepad2);
        GamepadEx operator = new GamepadEx(gamepad1);

        // --- 3. DRIVER BINDINGS (Gamepad 2) ---

        // Toggles
//        driver.getGamepadButton(GamepadKeys.Button.B)
//                .whenPressed(() -> driveSubsystem.toggleGoalLock());

        driver.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(() -> driveSubsystem.toggleReverse());

        // Reset Odometry
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(driveSubsystem.resetOdometryCommand(Pose.zero()));

        // Speed Multipliers

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(() -> driveSubsystem.setSpeedMult(0.5))
                .whenReleased(() -> driveSubsystem.setSpeedMult(1.0));

        DoubleSupplier forward = () -> -driver.getLeftY();
        DoubleSupplier strafe = driver::getLeftX;
        DoubleSupplier turn = driver::getRightX;

        // Set the Default Drive Command
        driveSubsystem.setDefaultCommand(driveSubsystem.manualDrive(forward, strafe, turn, () -> FIELD_CENTRIC));


        // --- 4. OPERATOR BINDINGS (Gamepad 1) ---

        // Shooter Logic
        operator.getGamepadButton(GamepadKeys.Button.Y).toggleWhenPressed(robotCommands.stopShot(),robotCommands.manualShoot(SHOOTER_SPEED)); // Emergency stop
        operator.getGamepadButton(GamepadKeys.Button.X).toggleWhenPressed(intake.extendIntakeCommand(),intake.retractIntakeCommand());
        // Load Logic (Dynamic power based on Right Bumper)
        operator.getGamepadButton(GamepadKeys.Button.A).whenPressed(intake.spinUpCommand()).whenReleased(intake.stopCommand());

        // Unload Logic
        operator.getGamepadButton(GamepadKeys.Button.B).whileHeld(
                new ParallelCommandGroup(
                    intake.spinDownCommand(),
                    conv.unLoadCommand()
                )
        );

        operator.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(Field::tipBasket);
    }

    @Override
    public void end() {
        super.end();
        if (driveSubsystem != null) driveSubsystem.stop();
    }

    @Override
    public void run() {
        super.run(); // Executes Command Scheduler
        Field.robotPose = driveSubsystem.getPose();

        // Telemetry
        joinedTelemetry.addData("Mode", FIELD_CENTRIC ? "Field Centric" : "Robot Centric");
        driveSubsystem.telemetryDebug(joinedTelemetry);
        shooter.debugTelemetry(joinedTelemetry);
        joinedTelemetry.update();
    }
}
