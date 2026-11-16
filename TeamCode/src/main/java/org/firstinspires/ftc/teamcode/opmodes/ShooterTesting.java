package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
@TeleOp(name = "ShooterTesting", group = "Testing")
public class ShooterTesting extends LinearOpMode {

    // Motor power, configurable live in Panels (-1.0 to 1.0).
    public static double shooterSpeed = -1;

    @Override
    public void runOpMode() {
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setPower(0);
        try {
            shooter.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            JoinedTelemetry joined = new JoinedTelemetry(
                    telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
            double ticksPerRevolution = shooter.getMotorType().getTicksPerRev();

            waitForStart();

            while (opModeIsActive()) {
                double requestedPower = shooterSpeed;
                double appliedPower = Double.isFinite(requestedPower)
                        ? Math.max(-1.0, Math.min(1.0, requestedPower)) : 0.0;
                if (gamepad1.x)
                    shooter.setPower(appliedPower);
                else
                    shooter.setPower(0.0);

                double ticksPerSecond = shooter.getVelocity();
                joined.addData("Requested power", requestedPower);
                joined.addData("Applied power", appliedPower);
                joined.addData("Motor speed (ticks/s)", ticksPerSecond);
                if (Double.isFinite(ticksPerRevolution) && ticksPerRevolution > 0) {
                    joined.addData("Motor speed (RPM)", ticksPerSecond * 60.0 / ticksPerRevolution);
                } else {
                    joined.addData("Motor speed (RPM)", "Unavailable: invalid ticks per revolution");
                }
                joined.update();

                idle();
            }
        } finally {
            shooter.setPower(0);
        }
    }
}
