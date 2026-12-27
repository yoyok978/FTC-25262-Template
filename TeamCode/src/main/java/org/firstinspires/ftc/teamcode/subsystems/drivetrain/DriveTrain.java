package org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.skeletonarmy.marrow.weaver.*;
import com.skeletonarmy.marrow.zones.CompositeZone;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Configurable
public class DriveTrain extends SubsystemBase {
    private final Follower follower;
    private final JoinedTelemetry joinedTelemetry;
    private static final PoseFactory POSE_FACTORY = PoseFactory.degrees();

    private boolean isReversed = false;
    public static double speedMult = 0.75;
    private boolean hiveLock = false;
    public static double GOAL_LOCK_P = 1.0;
    public static double GOAL_LOCK_I = 0.0;
    public static double GOAL_LOCK_D = 1.0;


    public DriveTrain(HardwareMap hardwareMap, Pose startingPose, JoinedTelemetry joinedTelemetry) {
        super();

        follower = Constants.create(hardwareMap);
        follower.setPose(startingPose);
        follower.manual(DrivePowers.zero());

        Field.robotPose = startingPose;

        Weaver.setConfig(new PathConfig()
                .clearance(6.5)
                .intakeWidth(7.0)
                .robotWidth(18.5)
                .robotHeight(18.5));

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
        double angle = -heading + (isReversed ? Math.PI : 0);
        double robotForward = forward * Math.cos(angle) - strafe * Math.sin(angle);
        double robotStrafe = forward * Math.sin(angle) + strafe * Math.cos(angle);
        DrivePowers powers = new DrivePowers(robotForward, robotStrafe, turn);
        if (fieldCentric) {
            powers = ManualDrive.fieldCentric(powers, follower.pose().heading());
        }

        if (hiveLock) {
            Pose hivePose = Field.getHiveFromSide(Field.lastKnownHiveSideUp);

            double dx = hivePose.x() - currentPose.x();
            double dy = hivePose.y() - currentPose.y();
            double hiveHeading = (dx == 0 && dy == 0) ? heading : Math.atan2(dy, dx);

            powers = ManualDrive.headingLock(follower, new PIDController(GOAL_LOCK_P,GOAL_LOCK_I,GOAL_LOCK_D), powers, hiveHeading);

        }


        follower.manual(powers);
    }

    public void toggleReverse() {
        isReversed = !isReversed;
    }
    public void toggleGoalLock() {
        hiveLock = !hiveLock;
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
        CompositeZone flowers_zone = new CompositeZone(Field.flowers);
        CompositeZone hive_base_zone = new CompositeZone(Field.hive_base);

        PathResult result = Weaver.builder()
                .start(PedroPathingConverter.toPoint(follower.pose()))
                .end(
                        PedroPathingConverter.toPoint(pose), HeadingPolicy.FREE
                )
                .obstacles(flowers_zone, hive_base_zone)
                .build();
        return new FollowPathCommand(follower,PedroPathingConverter.toPath(result).constant(pose));
    }


    /**
     *
     * @param through - Poses for the robot to go through, and will stopMotor on the last
     * @return a FollowPathCommand that goes through the provided poses
     */
    public Command driveThrough(Pose... through ){
        return drivePath(Paths.through(through));
    }

    /** Rebuilds the route from the current pose each time the search changes sides. */
//    public Command driveToShoot(Supplier<Pose> shootPoseSupplier) {
//        return new DeferredCommand(() -> {
//            Field.robotSide = Field.HiveSide.TRANSITION;
//            return new FollowPathCommand(follower, shootingPath(shootPoseSupplier.get()));
//        }, Collections.singletonList(this));
//    }
//
//    /** Plans around the flowers and hive bases in absolute field coordinates. */
//    private Path shootingPath(Pose shootPose) {
//        CompositeZone flowers_zone = new CompositeZone(Field.flowers);
//        CompositeZone hive_base_zone = new CompositeZone(Field.hive_base);
//
//        PathResult result = Weaver.builder()
//                .start(PedroPathingConverter.toPoint(follower.pose()))
//                .end(
//                        PedroPathingConverter.toPoint(shootPose), HeadingPolicy.FREE
//                )
//                .obstacles(flowers_zone, hive_base_zone)
//                .build();
//
//        return PedroPathingConverter.toPath(result).linear(follower.pose(), shootPose);
//    }
    public Command driveToShoot(){
        // If there is a need to change sides, mirror the pose factory and the rest of the code stays the same
        if (Field.lastKnownHiveSideUp == Field.HiveSideUp.TRANSITION) {
            POSE_FACTORY.mirrorY(70.75);
        }

        Pose shootPose = Field.getHiveLocationFromSide(Field.lastKnownHiveSideUp);

        CompositeZone flowers_zone = new CompositeZone(Field.flowers);
        CompositeZone hive_base_zone = new CompositeZone(Field.hive_base);

        PathResult result = Weaver.builder()
                .start(PedroPathingConverter.toPoint(follower.pose()))
                .addTarget(
                        PedroPathingConverter.toPoint(shootPose), HeadingPolicy.FREE
                )
                .obstacles(flowers_zone, hive_base_zone)
                .build();

        return new FollowPathCommand(follower,PedroPathingConverter.toPath(result));
    }


    @Override
    public void periodic() {
        // This runs automatically every loop cycle through the Command Scheduler!
        follower.update();

        Field.robotPose = follower.pose();

        telemetryDebug(joinedTelemetry);
    }

    /**
     * Movement telemetry
     * @param telemetry Robot Telemetry
     */
    public void telemetryDebug(JoinedTelemetry telemetry) {
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Reverse Mode", isReversed ? "ACTIVE" : "DISABLED");
    }
}
