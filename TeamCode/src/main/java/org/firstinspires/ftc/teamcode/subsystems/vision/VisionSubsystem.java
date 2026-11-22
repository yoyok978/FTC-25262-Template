package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import static org.firstinspires.ftc.vision.VisionPortal.CameraState;


@Configurable
public class VisionSubsystem extends SubsystemBase {
    public enum Pipeline {APRILTAG, OFF}

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagDetector;
    
    private final HardwareMap hardwareMap;
    
    public static Pipeline pipeline;
    public static String cameraName = "Webcam";



    private int numOfConsDet = 0;

    public VisionSubsystem(HardwareMap hardwareMap, Pipeline pipeline) {
        super();
        this.hardwareMap = hardwareMap;
        VisionSubsystem.pipeline = pipeline;
    }
    @Override
    public void periodic(){
        if (pipeline == Pipeline.OFF && visionPortal.getCameraState() == CameraState.STREAMING){
            visionPortal.stopStreaming();
        } else if (pipeline == Pipeline.APRILTAG) {
            if (visionPortal.getCameraState() == CameraState.CAMERA_DEVICE_READY) {
                initAprilTag(hardwareMap);
                visionPortal.resumeStreaming();
            }
        }
    }

    private void detectBasketTippedSide() {

        List<AprilTagDetection> currentDetections = aprilTagDetector.getDetections();


        for (AprilTagDetection detection: currentDetections) {

            if (detection instanceof AprilTagClusterDetection && Field.elapsedTime.nanoseconds() - detection.frameAcquisitionNanoTime < Field.minDetectionsForCertainty) {
                AprilTagClusterDetection cluster = ((AprilTagClusterDetection) detection);
                if (cluster.metadata.name.charAt(0) == Field.alliance.ch && Math.abs(cluster.ftcPose.roll) < 90){
                    numOfConsDet++;
                } else if (numOfConsDet > 0){
                    numOfConsDet--;
                }
            }

        }

        if (numOfConsDet == 0){
            Field.currentHiveSideUp = Field.HiveSideUp.TRANSITION;

        }


    }

    public Command updatedHiveTippedSide(){
        return new ParallelRaceGroup(
                new WaitCommand(100),
                new LambdaCommand()
                        .setInitialize(() -> {this.numOfConsDet = 0;})
                        .setExecute(this::detectBasketTippedSide)
                        .setIsFinished(() -> numOfConsDet > Field.minDetectionsForCertainty)
                        .setEnd(this::tryTip)
                );
    }

    private void tryTip() {
        if (numOfConsDet < Field.minDetectionsForCertainty) {
            Field.tipBasket();
        }
    }

    private void initAprilTag(HardwareMap hardwareMap) {
         aprilTagDetector = new AprilTagProcessor.Builder()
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
