package org.firstinspires.ftc.teamcode.field;

import com.qualcomm.robotcore.util.ElapsedTime;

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

    /**
     * Tips the basket, UNKNOWN remains UNKNOWN
     *
     * @return new side pointing up
     */
    public static HiveSideUp tipBasket() {

        if (Field.lastKnownHiveSideUp == HiveSideUp.AUDIENCE)
            lastKnownHiveSideUp = HiveSideUp.SCORING;
        else if (lastKnownHiveSideUp == HiveSideUp.SCORING)
            lastKnownHiveSideUp = HiveSideUp.AUDIENCE;
        return lastKnownHiveSideUp;
    }
}
