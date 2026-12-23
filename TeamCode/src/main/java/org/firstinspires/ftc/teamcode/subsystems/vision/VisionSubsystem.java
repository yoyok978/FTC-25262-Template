package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Field;


@Configurable
public class VisionSubsystem extends SubsystemBase {
    Telemetry normalTelemetry;
    JoinedTelemetry joinedTelemetry;
    private static final int CLUSTER_PIPELINE = 0;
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
    private int consecutiveNegDetections = 0;

    public VisionSubsystem(HardwareMap hardwareMap, JoinedTelemetry telemetry, Telemetry normalTelemetry) {
        super();
        this.joinedTelemetry = telemetry;
        this.normalTelemetry = normalTelemetry;
        // Keep the robot running without vision if the Limelight isn't configured
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(CLUSTER_PIPELINE);
            limelight.start();
            telemetry.addData("LimeLight Status", "Initialized");
        } else
            telemetry.addData("LimeLight Status", "Not Detected");
        telemetry.update();
    }

    public void per() {
        joinedTelemetry.addData("ng", this.consecutiveNegDetections);
        joinedTelemetry.update();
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
        if (timeSinceLastFrame > this.timeSinceLastFrame)
            return;

        joinedTelemetry.update();
        if (clusterId != NO_TAG)
            this.consecutiveNegDetections = 0;
        else
            ++this.consecutiveNegDetections;
    }

    public void setAlliance(Field.Alliance alliance) {
        if (limelight == null) return;
        limelight.updatePythonInputs(new double[]{1, alliance.ordinal(), CAMERA_PITCH, 0, 0, 0, 0, 0});
        joinedTelemetry.addData("Vision Alliance Set", alliance.toString());
    }

    public Command updatedHiveTippedSide() {
        return new ParallelRaceGroup(
                new WaitCommand(10000),
//                new LambdaCommand()
//                        .setExecute(this::per)
//                        .setIsFinished(() -> {
//                            System.out.println("NEG: " + this.consecutiveNegDetections);
//                            return this.consecutiveNegDetections >= Field.minNegativeDetections;
//                        })
//                        .setEnd(this::tryTip)
                new TipDetCommand(this)
        );
    }

    private void tryTip() {
        System.out.println( "SideUp" + Field.lastKnownHiveSideUp + " NG" + this.consecutiveNegDetections);
        if (this.consecutiveNegDetections >= 0 /*Field.minNegativeDetections*/) {
            System.out.println(Field.lastKnownHiveSideUp);
            Field.tipBasket();
            System.out.println(Field.lastKnownHiveSideUp);
            System.out.println( "SideUp" + Field.lastKnownHiveSideUp + " NG" + this.consecutiveNegDetections);
        }
        this.consecutiveNegDetections = 0;
    }

    class TipDetCommand extends CommandBase{
        VisionSubsystem visionSubsystem;
        TipDetCommand(VisionSubsystem visionSubsystem) {
            this.visionSubsystem = visionSubsystem;
        }

        @Override
        public void execute() {
            per();
        }

        @Override
        public void end(boolean interrupted) {
            tryTip();
        }

        @Override
        public boolean isFinished() {
            System.out.println("NEG: " + visionSubsystem.consecutiveNegDetections);
            return visionSubsystem.consecutiveNegDetections >= Field.minNegativeDetections;
        }
    }
}