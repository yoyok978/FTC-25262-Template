package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import org.firstinspires.ftc.teamcode.subsystems.MotorCommands;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import java.util.function.BooleanSupplier;

@Configurable
public class Intake extends SubsystemBase {
    public static boolean isReversed = false;

    public static String motorName = "intake";
    public static String servoName = "inServo";
    private final MotorEx intakeMotor;
    private final ServoEx intakeServo;



    public Intake(final HardwareMap hMap){
        intakeMotor = new MotorEx(hMap, motorName, Motor.GoBILDA.RPM_435);
        intakeServo = new ServoEx(hMap, servoName);

        intakeMotor.setRunMode(Motor.RunMode.VelocityControl);
        intakeMotor.setInverted(isReversed);
        intakeMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);


        register();
        setDefaultCommand(defaultStopCommand());
    }

    public void spinDown() {
        intakeMotor.set(-0.2);
    }

    public void spinDown(double power) {
        intakeMotor.set(-power);
    }
    public void spinUp() {
        intakeMotor.set(1);
    }

    public void spinUp(double power) {
        intakeMotor.set(power);
    }

    public void stopMotor(){
        intakeMotor.stopMotor();
    }

    public double getVelocity() {
        return intakeMotor.getCorrectedVelocity();
    }

    public boolean isOverCurrent() {
        return intakeMotor.isOverCurrent();
    }

    public void extendIntake() {
        intakeServo.set(1);
    }
    public void retractIntake() {
        intakeServo.set(0);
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
        BooleanSupplier isExtended = () -> intakeServo.get() == 1;
        return new LambdaCommand()
                .setInitialize(this::extendIntake)
                .setIsFinished(isExtended);
    }
    public Command retractIntakeCommand() {
        BooleanSupplier isRetracted = () -> intakeServo.get() == 0;
        return new LambdaCommand()
                .setInitialize(this::retractIntake)
                .setIsFinished(isRetracted);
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
