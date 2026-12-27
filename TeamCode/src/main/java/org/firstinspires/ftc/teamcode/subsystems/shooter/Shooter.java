package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.subsystems.MotorCommands;

@Configurable
public class Shooter extends SubsystemBase {

    public static final double KP = 50.0;
    public static final double KI = 0.0;
    public static final double KD = 5.0;
    public static final double KF = 16.0;
    public static double DEFAULT_SPINUP_VELOCITY = 794.0;
    public static double VELOCITY_TOLERANCE = 2.0;

    public static String MOTOR_NAME = "shooter";

    // Motor configuration flags
    public static boolean isReversed = false; // Original was FORWARD
//    public static boolean leftIsReversed = true;   // Original was REVERSE

    private final MotorEx motor;
//    private final MotorEx leftMotor;

    public Shooter(final HardwareMap hMap) {
        // Instantiate using SolversLib MotorEx wrappers (Placeholder RPM depending on your actual shooter motors)
        motor = new MotorEx(hMap, MOTOR_NAME, Motor.GoBILDA.BARE);
//        leftMotor = new MotorEx(hMap, leftName, Motor.GoBILDA.BARE);

        motor.setRunMode(Motor.RunMode.VelocityControl); // Corresponds to RUN_USING_ENCODER
//        leftMotor.setRunMode(Motor.RunMode.VelocityControl);
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        motor.setInverted(isReversed);
//        leftMotor.setInverted(leftIsReversed);

        // Grab underlying SDK hardware for custom PIDF and raw TPS velocity control
        DcMotorEx rawMotor = motor.motorEx;
//        DcMotorEx rawLeft = leftMotor.motorEx;

        // Apply custom PIDF coefficients from the original RoadRunner code
        PIDFCoefficients coefficients = new PIDFCoefficients(KP, KI, KD, KF);
        rawMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, coefficients);
//        rawLeft.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, coefficients);

        register();
        setDefaultCommand(defaultStopCommand());
    }

    public void debugTelemetry(JoinedTelemetry telemetry) {
        telemetry.addData("Speed:", motor.getVelocity());
    }

    // ==========================================
    // ATOMIC ACTIONS (Raw hardware control)
    // ==========================================

    public void setVelocity(double velTPS) {
        motor.setVelocity(velTPS);
//        leftMotor.setVelocity(velTPS);
    }

    public void setPower(double power) {
        motor.set(power);
//        leftMotor.set(power);
    }

    public void stop() {
        motor.stopMotor();
//        leftMotor.stopMotor();
    }

    public boolean isOverCurrent() {
        return motor.isOverCurrent(); // || leftMotor.isOverCurrent();
    }

    public boolean isAtTargetVelocity(double targetVelocity) {
        double vel = motor.getVelocity();
//        double velRight = leftMotor.getVelocity();

        // Checks if both motors have reached the target velocity (accounting for tolerance)
        return Math.abs(vel - targetVelocity) < VELOCITY_TOLERANCE;
    }

    // ==========================================
    // COMMAND FACTORIES
    // ==========================================

    /**
     * Spins the shooter up to a specified velocity in TPS.
     * Interrupts automatically and stops if an over-current spike is detected.
     */
    public Command spinUpCommand(double velTPS) {
        return MotorCommands.createInitOnly(() -> setVelocity(velTPS), this::stop, this::isOverCurrent, this);
    }

    /**
     * Spins the shooter up to the default configuration velocity.
     */
    public Command spinUpCommand() {
        return spinUpCommand(DEFAULT_SPINUP_VELOCITY);
    }

    /**
     * Unloads the shooter with a specific power fraction.
     */
    public Command unloadShooterCommand(double power) {
        return MotorCommands.createInitOnly(() -> setPower(power), this::stop, this::isOverCurrent, this);
    }

    /**
     * Safety command to keep the shooter stopped when not in active use.
     */
    public Command stopCommand() {
        return new InstantCommand(this::stop, this);
    }

    public Command defaultStopCommand() {
        return new RunCommand(this::stop, this);
    }
}
