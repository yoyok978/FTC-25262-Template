package org.firstinspires.ftc.teamcode.subsystems.conv;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import org.firstinspires.ftc.teamcode.subsystems.MotorCommands;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

@Configurable
public class Conv extends SubsystemBase {
    // Set to true to match RoadRunner's original setting of DcMotorEx.Direction.REVERSE
    public static boolean isReversed = true;

    private final CRServo convServo;
    public static String servoName = "convServo";


    public Conv(final HardwareMap hMap) {
        convServo = new CRServo(hMap, servoName);

        // The RR code used RUN_USING_ENCODER, which corresponds to VelocityControl in SolversLib
        convServo.setRunMode(Motor.RunMode.RawPower);
        convServo.setInverted(isReversed);

        register();
        setDefaultCommand(defaultStopCommand());


    }

    // ==========================================
    // ATOMIC ACTIONS (Raw hardware control)
    // ==========================================

    public void setPower(double power) {
        convServo.set(power);
    }

    public void stop() {
        convServo.stopMotor();
    }

    public double getVelocity() {
        return convServo.getCorrectedVelocity();
    }

    public double getCurrentPosition() {
        return convServo.getCurrentPosition();
    }


    // ==========================================
    // COMMAND FACTORIES
    // ==========================================

    public Command loadCommand() {
        return new LambdaCommand()
                .setInitialize(() ->setPower(1))
                .setEnd(this::stop);
    }

    public Command unLoadCommand() {
        return new LambdaCommand()
                .setInitialize(() -> setPower(-1))
                .setEnd(this::stop);
    }
//    public Command prepareToShootCommand(int targetPosition) {
//        return MotorCommands.createInitOnly(() -> setPower(-0.3), this::stop,
//                () -> getCurrentPosition() < (targetPosition - 20) , this);
//    }

    public Command stopCommand() {
        return new InstantCommand(this::stop, this);
    }

    public Command defaultStopCommand() {
        return new RunCommand(this::stop, this);
    }
}
