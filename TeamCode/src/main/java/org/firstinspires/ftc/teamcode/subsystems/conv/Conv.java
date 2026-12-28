package org.firstinspires.ftc.teamcode.subsystems.conv;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;

@Configurable
public class Conv extends SubsystemBase {
    public static boolean isReversed = false;
    public static String servoName = "convServo";
    private final CRServo convServo;

    public Conv(final HardwareMap hMap) {
        convServo = hMap.get(CRServo.class, servoName);
        convServo.setDirection(isReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        stop();
        register();
        setDefaultCommand(defaultStopCommand());
    }

    public void setPower(double power) {
        convServo.setPower(power);
    }

    public void stop() {
        setPower(0);
    }

    public Command loadCommand() {
        return new StartEndCommand(() -> setPower(1), this::stop, this);
    }

    public Command unLoadCommand() {
        return new StartEndCommand(() -> setPower(-1), this::stop, this);
    }

    public Command stopCommand() {
        return new InstantCommand(this::stop, this);
    }

    public Command defaultStopCommand() {
        return new RunCommand(this::stop, this);
    }
}
