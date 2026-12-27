package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

/**
 * Used To save and compute known game field state during a match
 */
public class Field {
    public enum Alliance {
        RED('R'), BLUE('B');
        public final char ch;

        Alliance(char b) {
            this.ch = b;
        }
    }
    public enum HiveSideUp {
        AUDIENCE,
        SCORING,
        TRANSITION;
    }

    // To change in config OpMode, default is RED
    public static Alliance alliance = Alliance.RED;
    public static final Pose startingPose = new Pose(0, 0, 0);
    public static HiveSideUp lastKnownHiveSideUp = HiveSideUp.AUDIENCE;

    public static Pose robotPose = Pose.zero(); // default starting value doesnt matter
    public static final Pose parkingPose = new Pose(14, 115, 0);
    public static ElapsedTime elapsedTime = new ElapsedTime(ElapsedTime.MILLIS_IN_NANO);
    public static int minNegativeDetections = 10;
        public static final PolygonZone[] hive_base = {
            new PolygonZone(new Point(45, 91), new Point(45, 50), new Point(51, 50), new Point(51, 91)),
            new PolygonZone(new Point(93, 50), new Point(93, 91), new Point(96, 91), new Point(96, 50))
    };

    public static final CircleZone BLUE_SCORING_FLOWER = new CircleZone(new Point(140, 96), 6);
    public static final CircleZone BLUE_AUDIENCE_FLOWER = new CircleZone(new Point(94, 3), 6);
    public static final CircleZone RED_SCORING_FLOWER = new CircleZone(new Point(1.5, 47), 6);
    public static final CircleZone RED_AUDIENCE_FLOWER = new CircleZone(new Point(46, 140), 6);

    public static final CircleZone[] flowers = {
            RED_AUDIENCE_FLOWER,
            RED_SCORING_FLOWER,
            BLUE_AUDIENCE_FLOWER,
            BLUE_SCORING_FLOWER
    };

    public static Point getFlowerFromHiveSide(HiveSideUp flowerSide) {
        if (flowerSide == HiveSideUp.AUDIENCE)
            return alliance == Alliance.RED ? RED_AUDIENCE_FLOWER.getPosition() : BLUE_AUDIENCE_FLOWER.getPosition();

        return alliance == Alliance.RED ? RED_SCORING_FLOWER.getPosition() : BLUE_SCORING_FLOWER.getPosition();
    }

    public static Pose getHiveLocationFromSide(HiveSideUp side) {
        switch (side) {
            case SCORING:
                return new Pose(55, 26, Math.PI / 2);
            case AUDIENCE:
                return new Pose(55, 115, Math.PI * 1.5);
            default:
                return new Pose(0, 0);
        }
    }
    public static Pose getHiveFromSide(HiveSideUp side) {
        switch (side) {
            case SCORING:
                return new Pose(58, 87);
            case AUDIENCE:
                return new Pose(58, 57);
            default:
                return new Pose(0, 0);
        }
    }
    /**
     * Tips the basket, UNKNOWN remains UNKNOWN
     *
     * @return new side pointing up
     */
    public static void tipBasket() {
        if (Field.lastKnownHiveSideUp == HiveSideUp.AUDIENCE)
            Field.lastKnownHiveSideUp = HiveSideUp.SCORING;
        else if (Field.lastKnownHiveSideUp == HiveSideUp.SCORING)
            Field.lastKnownHiveSideUp = HiveSideUp.AUDIENCE;
    }
}