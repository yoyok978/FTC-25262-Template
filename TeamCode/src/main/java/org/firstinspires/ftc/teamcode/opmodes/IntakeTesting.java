package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@Configurable
@TeleOp(name = "IntakeTesting")
public class IntakeTesting extends LinearOpMode {

    public static double motorSpeed = 0.2;
    public static double servoSpeed = 1;

    @Override
    public void runOpMode() {

        DcMotor motor = hardwareMap.get(DcMotor.class, "intake");
        CRServo crServo = hardwareMap.get(CRServo.class, "inServo");

        waitForStart();

        if (opModeIsActive()) {
            // Pre-run
            while (opModeIsActive()) {

                if (gamepad1.x){
                    motor.setPower(motorSpeed);
                    crServo.setPower(servoSpeed);
                }
                else {
                    motor.setPower(0);
                    crServo.setPower(0);
                }
                // OpMode loop

            }
        }
    }
}