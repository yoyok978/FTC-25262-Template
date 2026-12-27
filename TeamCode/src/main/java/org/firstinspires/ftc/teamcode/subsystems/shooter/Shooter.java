package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;

@Configurable
public class Shooter extends SubsystemBase {

    public static final double KP = 50.0;
    public static final double KI = 0.0;
    public static final double KD = 5.0;
    public static final double KF = 16.0;
    public static double DEFAULT_SPINUP_VELOCITY = 1200;
    public static double VELOCITY_TOLERANCE = 2.0;

    public static String MOTOR_NAME = "shooter";

    public static boolean isReversed = false;
    private final DcMotorEx motor;
    private double targetVelocityTPS;

    public Shooter(final HardwareMap hMap) {
        motor = hMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setPower(0);
        motor.setDirection(isReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(KP, KI, KD, KF));

        register();
        setDefaultCommand(defaultStopCommand());
    }

    public void debugTelemetry(JoinedTelemetry telemetry) {
        double measuredTPS = motor.getVelocity();
        telemetry.addData("Shooter actual (ticks/s)", measuredTPS);
        telemetry.addData("Shooter target (ticks/s)", targetVelocityTPS);
        telemetry.addData("Shooter error (ticks/s)", targetVelocityTPS - measuredTPS);
    }

    // ==========================================
    // ATOMIC ACTIONS (Raw hardware control)
    // ==========================================

    public void setVelocity(double velTPS) {
        motor.setVelocity(velTPS);
        targetVelocityTPS = velTPS;
    }

    public void setPower(double power) {
        motor.setPower(power);
        targetVelocityTPS = 0;
    }

    public void stop() {
        setPower(0);
    }

    public boolean isAtTargetVelocity(double targetVelocity) {
        double vel = motor.getVelocity();

        // Check the measured speed against the target.
        return Math.abs(vel - targetVelocity) < VELOCITY_TOLERANCE;
    }

    // ==========================================
    // COMMAND FACTORIES
    // ==========================================

    /**
     * Spins the shooter up to a specified velocity in TPS.
     */
    public Command spinUpCommand(double velTPS) {
        return new StartEndCommand(() -> setVelocity(velTPS), this::stop, this);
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
        return new StartEndCommand(() -> setPower(power), this::stop, this);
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
