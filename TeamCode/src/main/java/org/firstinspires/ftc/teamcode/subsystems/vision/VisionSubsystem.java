package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;


@Configurable
public class VisionSubsystem extends SubsystemBase {

    JoinedTelemetry telemetry;

    private static final int CLUSTER_PIPELINE = 1;
    public static double CAMERA_PITCH = 35.6;

    public static final int NO_TAG = -1;
    private static final int CLUSTER_ID = 0, NUM_TAGS = 1, RANGE = 2, BEARING = 3,
            HEIGHT = 4, ELEVATION = 5, STICKER_PITCH = 6, ROLL = 7;
    private Limelight3A limelight;
    private int clusterId = NO_TAG;
    private int numTags = 0;
    private double range = 0;
    private double bearing = 0;
    private double height = 0;
    private double elevation = 0;
    private double stickerPitch = 0;
    private double roll = 0;
    private double latency = 0;
    private long timeSinceLastFrame = 0;



    private int numOfConsDet = 0;

    public VisionSubsystem(HardwareMap hardwareMap, JoinedTelemetry telemetry) {
        super();
        this.telemetry = telemetry;
        // Keep the robot running without vision if the Limelight isn't configured
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(CLUSTER_PIPELINE);
            limelight.start();
            telemetry.addData("LimeLight Status", "Initialized");
        }
        else
            telemetry.addData("LimeLight Status", "Not Detected");
        telemetry.update();
    }

    @Override
    public void periodic() {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        double[] py = (result != null) ? result.getPythonOutput() : null;

        if (py != null && py.length >= 8 && py[CLUSTER_ID] >= 0) {
            clusterId = (int) py[CLUSTER_ID];
            numTags = (int) py[NUM_TAGS];
            range = py[RANGE];
            bearing = py[BEARING];
            height = py[HEIGHT];
            elevation = py[ELEVATION];
            stickerPitch = py[STICKER_PITCH];
            roll = py[ROLL];
            latency = result.getCaptureLatency() + result.getTargetingLatency();

            //        Math.abs(py[ROLL]) < 90 ? "right-side up" : "upside down");
        } else {
            clusterId = NO_TAG;
            numTags = 0;
            range = 0;
            bearing = 0;
            height = 0;
            elevation = 0;
            stickerPitch = 0;
            roll = 0;
            latency = 0;
        }

        long timeSinceLastFrame = (limelight != null) ? limelight.getTimeSinceLastUpdate() : Long.MAX_VALUE;
        if (timeSinceLastFrame < this.timeSinceLastFrame && clusterId != NO_TAG)
            numOfConsDet++;

    }

    public void setAlliance(Field.Alliance alliance) {
        if (limelight == null) return;
        limelight.updatePythonInputs(new double[]{1, alliance.ordinal(), CAMERA_PITCH, 0, 0, 0, 0, 0});
        telemetry.addData("Vision Alliance Set", alliance.toString());
    }

    private void detectBasketTippedSide() {

        // TODO switch logic tu use limelight output


        for (AprilTagDetection detection: currentDetections) {

            if (detection instanceof AprilTagClusterDetection && Field.elapsedTime.nanoseconds() - detection.frameAcquisitionNanoTime < Field.minDetectionsForCertainty) {
                AprilTagClusterDetection cluster = ((AprilTagClusterDetection) detection);
                if (cluster.metadata.name.charAt(0) == Field.alliance.ch){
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
                        .setIsFinished(() -> numOfConsDet <= Field.minDetectionsForCertainty)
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
