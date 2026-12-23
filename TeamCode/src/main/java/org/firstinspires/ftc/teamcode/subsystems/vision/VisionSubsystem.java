package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector.Action;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveDetector.Reading;

/**
 * Reads Limelight frames while parked and checks which side of the hive is up.
 */
@Configurable
public class VisionSubsystem extends SubsystemBase {
    public static double CAMERA_PITCH = 35.6;             // Camera tilt above horizontal in degrees.
    public static int MIN_NEGATIVE_DETECTIONS = 3;        // Consecutive misses before considering a move.
    public static int REQUIRED_POSITIVE_DETECTIONS = 3;   // SAME readings needed to confirm this side.
    public static int DETECTION_WINDOW_SIZE = 5;          // Number of recent readings used to count hits.
    public static int MAX_FRAME_AGE_MS = 500;            // Maximum time to trust a frame or wait for a new one.

    public static final int NO_TAG = -1;          // SnapScript reports this ID when no upright cluster is visible.
    private static final int CLUSTER_PIPELINE = 0; // Limelight pipeline that runs the hive SnapScript.

    // SnapScript output indices for the cluster's base ID, visible tag count, pitch and roll in degrees.
    private static final int CLUSTER_ID = 0, NUM_TAGS = 1, STICKER_PITCH = 6, ROLL = 7;

    private final JoinedTelemetry joinedTelemetry; // Sends vision status to the Driver Station and Panels.
    private final Limelight3A limelight;           // Null if the camera is absent from the hardware map.
    private Field.HiveSide lastConfirmedSide;    // Last side confirmed by vision, remembered across drives.

    /**
     * Starts the cluster pipeline if the camera is configured and reports its status.
     */
    public VisionSubsystem(HardwareMap hardwareMap, JoinedTelemetry telemetry, Telemetry normalTelemetry) {
        joinedTelemetry = telemetry;
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(CLUSTER_PIPELINE);
            limelight.start();
            telemetry.addData("LimeLight Status", "Initialized");
        } else {
            telemetry.addData("LimeLight Status", "Not Detected");
        }
        telemetry.update();
    }

    /**
     * Sends the alliance filter and camera mounting angle to the SnapScript.
     */
    public void setAlliance(Field.Alliance alliance) {
        if (limelight == null) return;
        // The first 1 enables robot inputs. The script expects RED = 0 and BLUE = 1.
        limelight.updatePythonInputs(new double[]{1, alliance.ordinal(), CAMERA_PITCH, 0, 0, 0, 0, 0});
        joinedTelemetry.addData("Vision Alliance Set", alliance.toString());
    }

    /**
     * Creates a stationary check that can keep searching after both ends look empty.
     */
    public HiveCheck checkHive(boolean continuousSearch) {
        return new HiveCheck(continuousSearch);
    }

    /**
     * Converts one SnapScript result to a reading, or returns null for unusable data.
     */
    private Reading classify(double[] py) {
        if (py == null || py.length < 8) return null;
        for (int i = 0; i < 8; i++) {
            if (!Double.isFinite(py[i])) return null;
        }
        // A valid no-target frame has ID -1 and zero tags. The SDK pads empty results with zeros.
        if (py[CLUSTER_ID] == NO_TAG && py[NUM_TAGS] == 0) return Reading.NO_TARGET;
        // An upright cluster must have 1–4 whole tags and pass the script's roll and pitch checks.
        //TODO this isnt needed the script's output is valid in pitch and roll
        if (py[NUM_TAGS] < 1 || py[NUM_TAGS] > 4 || py[NUM_TAGS] != Math.rint(py[NUM_TAGS])
                || Math.abs(py[ROLL]) >= 90 || py[STICKER_PITCH] < 0) return null;

        // Each alliance has a different pair of cluster IDs. Ignore IDs outside that pair.
        boolean red = Field.alliance == Field.Alliance.RED;
        Field.HiveSide side;
        if (py[CLUSTER_ID] == (red ? 34 : 38))
            side = Field.HiveSide.AUDIENCE;
        else if (py[CLUSTER_ID] == (red ? 30 : 42))
            side = Field.HiveSide.SCORING;
        else
            return null;
        return side == Field.robotSide ? Reading.SAME : Reading.OPPOSITE;
    }

    /**
     * Watches the hive until the robot can shoot here or needs to change sides.
     */
    public final class HiveCheck extends CommandBase {
        private final HiveDetector detector;                  // Tracks readings and search progress across stops.
        private final ElapsedTime frameAge = new ElapsedTime(); // Local time since arrival or the last new frame.
        private double lastFrameTimestamp;                     // Camera timestamp used to skip duplicate frames.
        private Action action;                                 // Current decision that controls when this check ends.
        private String cluster;                                // Cluster ID or camera status shown in telemetry.
        private double stickerPitch;                           // Sticker tilt in degrees for the telemetry display.

        /**
         * Reserves the camera and copies the current detection thresholds into this check.
         */
        private HiveCheck(boolean continuousSearch) {
            addRequirements(VisionSubsystem.this);
            detector = new HiveDetector(DETECTION_WINDOW_SIZE, REQUIRED_POSITIVE_DETECTIONS,
                    MIN_NEGATIVE_DETECTIONS, continuousSearch);
        }

        /**
         * Starts a fresh observation window each time the robot arrives.
         */
        @Override
        public void initialize() {
            // Discard the cached frame from before the drive ended.
            LLResult cached = limelight == null ? null : limelight.getLatestResult();
            lastFrameTimestamp = cached == null ? Double.NaN : cached.getTimestamp();
            // Losing a previously confirmed target can justify a return trip if the hive tipped twice.
            detector.arrive(lastConfirmedSide == Field.robotSide);
            frameAge.reset();
            action = Action.WATCH;
            cluster = "Waiting";
            stickerPitch = 0;
        }

        /**
         * Checks for a stalled camera, processes the latest frame and reports progress.
         */
        @Override
        public void execute() {
            // A long gap breaks the streak even if a fresh frame is available now.
            if (frameAge.milliseconds() >= MAX_FRAME_AGE_MS) visionFault();
            readFrame();
            joinedTelemetry.addData("Action", action.name());
            joinedTelemetry.addData("Cluster ID", cluster);
            joinedTelemetry.addData("Sticker pitch", stickerPitch);
            joinedTelemetry.addData("Frame age (ms)", (long) frameAge.milliseconds());
            joinedTelemetry.addData("Positive frames", detector.hits());
            joinedTelemetry.addData("Consecutive misses", detector.misses());
        }

        /**
         * Passes each fresh, valid camera result to the detector exactly once.
         */
        private void readFrame() {
            LLResult result = limelight == null ? null : limelight.getLatestResult();
            double timestamp = result == null ? 0 : result.getTimestamp();
            if (!Double.isFinite(timestamp) || timestamp <= 0 || result.getStaleness() >= MAX_FRAME_AGE_MS) {
                visionFault();
                return;
            }
            // The scheduler can run several times before the camera produces another frame.
            if (timestamp == lastFrameTimestamp) return;
            lastFrameTimestamp = timestamp;
            frameAge.reset();

            double[] py = result.getPythonOutput();
            Reading reading = classify(py);
            if (reading == null) {
                visionFault();
                return;
            }
            cluster = Integer.toString((int) py[CLUSTER_ID]);
            stickerPitch = py[STICKER_PITCH];
            action = detector.observe(reading);
        }

        /**
         * Clears unreliable readings so a camera fault cannot count as a tip.
         */
        private void visionFault() {
            detector.clearFrames();
            action = Action.VISION_FAULT;
            cluster = "Unavailable";
            stickerPitch = 0;
        }

        /**
         * Returns whether the detector has confirmed the current shooting position.
         */
        public boolean isReady() {
            return action == Action.READY;
        }

        /**
         * Keeps watching during a hold or camera fault so detection can recover.
         */
        @Override
        public boolean isFinished() {
            return isReady() || action == Action.SWITCH_SIDE;
        }

        /**
         * Records the confirmed side or switches the drive target only on normal completion.
         */
        @Override
        public void end(boolean interrupted) {
            if (interrupted) return;
            if (isReady()) lastConfirmedSide = Field.robotSide;
            else if (action == Action.SWITCH_SIDE) Field.tipBasket();
        }
    }
}
