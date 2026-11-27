package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

@TeleOp(name = "arad", group = "or")
public class TestTeleOp extends OpMode {
	private Limelight3A limelight;
    private JoinedTelemetry tel;

    @Override
    public void init() {
        tel = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

		limelight = hardwareMap.get(Limelight3A.class, "limelight");
        tel.addData("Barad", "Dror");
        tel.update();
        limelight.pipelineSwitch(0);
        telemetry.setMsTransmissionInterval(11);
        limelight.start();
    }

    @Override
    public void loop() {
        tel.addData("Barad", "Dror");
        tel.update();

        LLResult result = limelight.getLatestResult();
        if (result != null) {
            if (result.isValid()) {
                Pose3D botpose = result.getBotpose();

                List<LLResultTypes.FiducialResult> barcodeResults = result.getFiducialResults();
                tel.addData("Barcodes", barcodeResults.size());
                for (LLResultTypes.FiducialResult br : barcodeResults) {
                    tel.addData("Barcode", "Data: %s", br.getFiducialId());
                    double y = br.getTargetPoseCameraSpace().getPosition().y;
                }
                tel.update();
            }
        }
    }
}
