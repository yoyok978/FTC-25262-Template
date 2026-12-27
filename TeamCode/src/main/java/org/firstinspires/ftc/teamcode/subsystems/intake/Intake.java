package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.teamcode.subsystems.MotorCommands;

@Configurable
public class Intake extends SubsystemBase {
    public static boolean isReversed = true;

    public static String motorName = "intake";
    public static String servoName = "inServo";
    private final DcMotorEx intakeMotor;
    private final Servo intakeServo;

    public Intake(final HardwareMap hMap) {
        intakeMotor = hMap.get(DcMotorEx.class, motorName);
        intakeServo = hMap.get(Servo.class, servoName);
        intakeMotor.setPower(0);
        intakeMotor.setDirection(isReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        register();
        setDefaultCommand(defaultStopCommand());
    }

    public void spinDown() {
        intakeMotor.setPower(-1);
    }

    public void spinDown(double power) {
        intakeMotor.setPower(-power);
    }
    public void spinUp() {
        intakeMotor.setPower(1);
    }

    public void spinUp(double power) {
        intakeMotor.setPower(power);
    }

    public void stopMotor(){
        intakeMotor.setPower(0);
    }

    public double getVelocity() {
        return intakeMotor.getVelocity();
    }

    public boolean isOverCurrent() {
        return intakeMotor.isOverCurrent();
    }

    public void extendIntake() {
        intakeServo.setPosition(1);
    }
    public void retractIntake() {
        intakeServo.setPosition(0);
    }
    
    // ==========================================
    // COMMAND FACTORIES
    // ==========================================

    // Compound Commands

    public Command intakeFlower() {
        return new ParallelCommandGroup(
                extendIntakeCommand(),
                spinUpCommand()
        );
    }

    public Command stopAndRetractIntake() {
        return new ParallelCommandGroup(
                retractIntakeCommand(),
                stopCommand()
        );
    }

    // Servo Commands
    public Command extendIntakeCommand() {
        return new InstantCommand(this::extendIntake);
    }

    public Command retractIntakeCommand() {
        return new InstantCommand(this::retractIntake);
    }

    // Motor commands
    // run until canceled or a fault is detected.
    public Command spinUpCommand() {
        return MotorCommands.createInitOnly(this::spinUp, this::stopMotor, this::isOverCurrent, this);
    }

    public Command spinDownCommand() {
        return MotorCommands.createInitOnly(this::spinDown, this::stopMotor, this::isOverCurrent, this);
    }

    // RunCommands repeatedly run every loop cycle until interrupted.
    // This is perfect for a default command that actively ensures the motor stays off.
    public Command stopCommand() {
        return new InstantCommand(this::stopMotor, this);
    }

    public Command defaultStopCommand() {
        return new RunCommand(this::stopMotor, this);
    }
}
