package org.firstinspires.ftc.teamcode.field;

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
    public enum HiveSideUp {AUDIENCE, SCORING, TRANSITION}

    // To change in config OpMode, default is RED
    public static Alliance alliance = Alliance.RED;
    public static HiveSideUp lastKnownHiveSideUp = HiveSideUp.AUDIENCE;
    public static HiveSideUp currentHiveSideUp = HiveSideUp.AUDIENCE;


    public static ElapsedTime elapsedTime = new ElapsedTime(ElapsedTime.MILLIS_IN_NANO);
    public static int minDetectionsForCertainty = 1000;
        public static final PolygonZone[] hive_base = {
            new PolygonZone(new Point(45, 91), new Point(45, 50), new Point(48, 50), new Point(48, 91)),
            new PolygonZone(new Point(93, 50), new Point(93, 91), new Point(96, 91), new Point(96, 50))
    };

    public static final CircleZone[] flowers = {
            new CircleZone(new Point(94, 3), 4),
            new CircleZone(new Point(1.5, 47), 4),
            new CircleZone(new Point(46, 140), 4),
            new CircleZone(new Point(140, 96), 4)
    };

    /**
     * Tips the basket, UNKNOWN remains UNKNOWN
     *
     * @return new side pointing up
     */
    public static void tipBasket() {
        if (Field.lastKnownHiveSideUp == HiveSideUp.AUDIENCE)
            lastKnownHiveSideUp = HiveSideUp.SCORING;
        else if (lastKnownHiveSideUp == HiveSideUp.SCORING)
            lastKnownHiveSideUp = HiveSideUp.AUDIENCE;
    }
}