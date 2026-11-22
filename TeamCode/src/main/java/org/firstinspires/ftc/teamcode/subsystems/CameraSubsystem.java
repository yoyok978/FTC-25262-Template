package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import static org.firstinspires.ftc.vision.VisionPortal.CameraState;


@Configurable
public class CameraSubsystem extends SubsystemBase {

    private VisionPortal visionPortal;
    
    private final HardwareMap hardwareMap;
    
    public static Pipeline pipeline;
    public static String cameraName = "Webcam";

    public enum  Pipeline {APRILTAG,OFF}

    public CameraSubsystem(HardwareMap hardwareMap, Pipeline pipeline) {
        super();
        this.hardwareMap = hardwareMap;
        CameraSubsystem.pipeline = pipeline;
    }
    @Override
    public void periodic(){
        if (pipeline == Pipeline.OFF && visionPortal.getCameraState() != CameraState.CAMERA_DEVICE_READY){
            visionPortal.stopStreaming();
        } else if (pipeline == Pipeline.APRILTAG) {
            if (visionPortal.getCameraState() != CameraState.STREAMING) {
                initAprilTag(hardwareMap);
                visionPortal.resumeStreaming();
            }
            detectIsTipped();
        }
    }

    private void detectIsTipped() {
    }

    private void initAprilTag(HardwareMap hardwareMap) {
        AprilTagProcessor aprilTagDetector = new AprilTagProcessor.Builder()
                // The following default settings are available to un-comment and edit as needed.
                //.setDrawAxes(false)
                //.setDrawCubeProjection(false)
                //.setDrawTagOutline(true)
                //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                //.setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                //.setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                //.setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                // ... these parameters are fx, fy, cx, cy.

                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, cameraName));
        builder.addProcessor(aprilTagDetector);
        
        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

    }
}
