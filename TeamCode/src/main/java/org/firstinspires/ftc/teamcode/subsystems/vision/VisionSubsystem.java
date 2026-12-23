package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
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
    private double lastFrameTimestamp = Double.NaN;
    private int consecutiveNegDetections = 0;
    private boolean waitingForTag;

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
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;
        if (result == null) return;

        // The scheduler can poll the same camera frame multiple times.
        double timestamp = result.getTimestamp();
        if (timestamp == 0 || timestamp == lastFrameTimestamp) return;
        lastFrameTimestamp = timestamp;
        double[] py = result.getPythonOutput();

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

        if (clusterId != NO_TAG) {
            waitingForTag = false;
            consecutiveNegDetections = 0;
        } else if (!waitingForTag) {
            consecutiveNegDetections++;
        }
        joinedTelemetry.addData("ng", consecutiveNegDetections);
        joinedTelemetry.update();
    }

    public void setAlliance(Field.Alliance alliance) {
        if (limelight == null) return;
        limelight.updatePythonInputs(new double[]{1, alliance.ordinal(), CAMERA_PITCH, 0, 0, 0, 0, 0});
        joinedTelemetry.addData("Vision Alliance Set", alliance.toString());
    }

    public Command updatedHiveTippedSide() {
        // SolversLib 0.3.6 skips end(false) for the winner of ParallelRaceGroup (also withTimeout).
        return new TipDetCommand();
    }

    class TipDetCommand extends CommandBase {
        private final ElapsedTime timer = new ElapsedTime();

        @Override
        public void initialize() {
            consecutiveNegDetections = 0;
            timer.reset();
        }

        @Override
        public void execute() {
            per();
        }

        @Override
        public void end(boolean interrupted) {
            if (!interrupted && consecutiveNegDetections >= Field.minNegativeDetections) {
                // One continuous loss of sight must not trigger another drive on the next repeat.
                waitingForTag = true;
                Field.tipBasket();
            }
        }

        @Override
        public boolean isFinished() {
            return consecutiveNegDetections >= Field.minNegativeDetections || timer.seconds() >= 10;
        }
    }
}
