package org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.CompositeZone;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Configurable
public class DriveTrain extends SubsystemBase {
    private final Follower follower;
    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();
    private final JoinedTelemetry joinedTelemetry;

    private boolean isReversed = false;
    public static double speedMult = 0.75;


    public DriveTrain(HardwareMap hardwareMap, Pose startingPose, JoinedTelemetry joinedTelemetry) {
        super();

        if (Field.alliance == Field.Alliance.BLUE)
            POSE_FACTORY.mirrorAroundPoint(70.75,70.75);

        follower = Constants.create(hardwareMap);
        follower.setPose(startingPose);
        follower.manual(DrivePowers.zero());

        Weaver.setConfig(new PathConfig()
                .intakeWidth(7.0)
                .robotWidth(18.0)
                .robotHeight(18.0));

        this.joinedTelemetry = joinedTelemetry;
    }

    /**
     * Converts field inputs to robot coordinates for Pedro 3 manual drive.
     * Handles Field Centric and Goal Lock internally to keep commands clean.
     */
    public void driveTeleOp(double forward, double strafe, double turn, boolean fieldCentric) {
        Pose currentPose = follower.pose();
        double heading = currentPose.heading();


        forward *= speedMult;
        strafe *= speedMult;
        turn *= speedMult;



        // 3. Send vectors to Pedro Pathing
        double angle = (fieldCentric ? -heading : 0) + (isReversed ? Math.PI : 0);
        double robotForward = forward * Math.cos(angle) - strafe * Math.sin(angle);
        double robotStrafe = forward * Math.sin(angle) + strafe * Math.cos(angle);
        follower.manual(robotForward, robotStrafe, Math.max(-1, Math.min(1, turn)));
    }

    public void toggleReverse() {
        isReversed = !isReversed;
    }

    /**
     *
     * @param mult  drive speed multiplier between 0 and 1
     */
    public void setSpeedMult(double mult) {
        speedMult = mult;
    }

    private void resetOdometry(Pose resetPose) {
        follower.setPose(resetPose);
    }

    public Command resetOdometryCommand(Pose resetPose){
        return new InstantCommand(() -> resetOdometry(resetPose), this);
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void stop() {
        follower.stop();
        follower.drivetrain.stop();
    }

    /**
     * @param forward A function which returns the forward input
     * @param strafe A function which returns the strafe input
     * @param turn A function which returns the turn input
     * @param fieldCentric A function which returns if the robot is FieldCentric
     * @return A command which drives the robot
     */
    public Command manualDrive(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn, BooleanSupplier fieldCentric){

        return new RunCommand(() ->
                driveTeleOp(
                        forward.getAsDouble(),
                        strafe.getAsDouble(),
                        turn.getAsDouble(),
                        fieldCentric.getAsBoolean()
                ),this);

    }

    public Command drivePath(Path path){
        return new FollowPathCommand(follower,path);
    }

    /**
     *
     * @param pose - a pose for the robot to go to
     * @return a FollowPathCommand that goes from robot position to inputted pose using the inputted pathType
     */
    public Command driveTo(Pose pose){
        return drivePath(Paths.line(follower.pose(),pose));
    }


    /**
     *
     * @param through - Poses for the robot to go through, and will stop on the last
     * @return a FollowPathCommand that goes through the provided poses
     */
    public Command driveThrough(Pose... through ){
        return drivePath(Paths.through(through));
    }

    public Command driveToShoot(){
        // If there is a need to change sides, mirror the pose factory and the rest of the code stays the same
        if (Field.currentHiveSideUp == Field.HiveSideUp.TRANSITION) {
            POSE_FACTORY.mirrorY(70.75);
        }

        //TODO put correct Shooting pose
        Pose shootPose = POSE_FACTORY.of(Pose.zero().x(),Pose.zero().y(),Pose.zero().heading());

        CompositeZone flowers_zone = new CompositeZone(Field.flowers);
        CompositeZone hive_base_zone = new CompositeZone(Field.hive_base);

        PathResult result = Weaver.builder()
                .start(PedroPathingConverter.toPoint(follower.pose()))
                .targets(
                        PedroPathingConverter.toPoint(shootPose)
                )
                .obstacles(flowers_zone, hive_base_zone)
                .build();

        return new FollowPathCommand(follower,PedroPathingConverter.toPath(result));
    }


    @Override
    public void periodic() {
        // This runs automatically every loop cycle through the Command Scheduler!
        follower.update();
        telemetryDebug(joinedTelemetry);
    }

    /**
     * Movement telemetry
     * @param telemetry Robot Telemetry
     */
    public void telemetryDebug(JoinedTelemetry telemetry) {
        telemetry.addData("Robot Pose", follower.pose().toString());
        telemetry.addData("Robot Velocity", follower.velocity().toString());
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Reverse Mode", isReversed ? "ACTIVE" : "DISABLED");

    }
}
