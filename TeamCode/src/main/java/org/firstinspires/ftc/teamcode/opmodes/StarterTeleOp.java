package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import org.firstinspires.ftc.teamcode.RobotCommandOpMode;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DriveTrain;

import java.util.function.BiFunction;
import java.util.function.Function;

/** MAIN STARTER: four mecanum motors, Pinpoint and pods REQUIRED. See README.md.
 * Copy: change file/class name and @TeleOp name together. Guide: doc/guide/06-driving.md.
 * Gamepad 1: left stick translates, right X turns, LB slows, X toggles field-centric,
 * D-pad UP establishes the CURRENT physical location/heading as pose zero.
 * Check: START with centered sticks gives zero powers; test robot-centric before field-centric.
 */

@Configurable
@TeleOp(name = "Starter TeleOp", group = "Team")
public class StarterTeleOp extends RobotCommandOpMode {
    private DriveTrain drive;
    private JoinedTelemetry joined;
    private boolean fieldCentric;

    public static Pose resetPose = Pose.zero();

    @Override public void initialize() {
        reset();
        fieldCentric = false;
        joined = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        drive = new DriveTrain(hardwareMap, Pose.zero());
        GamepadEx driverGamepad = new GamepadEx(gamepad1);
        driverGamepad.getGamepadButton(GamepadKeys.Button.X).whenPressed(() -> fieldCentric = !fieldCentric);
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(drive.resetOdometryCommand(resetPose));
        // Raw gamepad axes: up is negative Y, right is positive X. Pedro uses forward/left/CCW.
        drive.setDefaultCommand(drive.manualDrive(
                () -> deadband(-gamepad1.left_stick_y),
                () -> deadband(-gamepad1.left_stick_x),
                () -> deadband(-gamepad1.right_stick_x),
                () -> fieldCentric
                ));
        drive.setSpeedMult(1);
        BiFunction<Pose,Pose, Path> linePath = Paths::line;

        drive.driveTo(resetPose, linePath);
    }
    private static double deadband(double value) { return Math.abs(value) < 0.05 ? 0 : value; }

    @Override public void initialize_loop() {
        joined.addData("Required hardware", "4 mecanum motors + Pinpoint + odometry pods");
        joined.addData("Next", "START enables joystick driving. Verify configuration first.");
        joined.update();
    }
    @Override public void run() {
        super.run(); // Runs subsystem periodic(), buttons and commands once each loop.
        joined.addData("Control frame", fieldCentric ? "Field" : "Robot");
        drive.telemetryDebug(joined);
        joined.update();
    }
    @Override public void end() {
        try { super.end(); } finally { if (drive != null) drive.stop(); }
    }
}
