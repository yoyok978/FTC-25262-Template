package org.firstinspires.ftc.teamcode.field;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Used To save and compute known game field state during a match
 */
public class Field {
    public enum TeamColor {
        RED('R'), BLUE('B'), UNINITIALIZED('U');
        public final char ch;

        TeamColor(char b) {
            this.ch = b;
        }
    }

    public enum BasketSideUp {AUDIENCE, SCORING, TRANSITION, UNKNOWN}

    public static TeamColor teamColor = TeamColor.UNINITIALIZED;
    public static BasketSideUp lastBasketSideUp = BasketSideUp.UNKNOWN;
    public static BasketSideUp currentBasketSideUp = BasketSideUp.UNKNOWN;


    public static ElapsedTime elapsedTime = new ElapsedTime(ElapsedTime.MILLIS_IN_NANO);
    public static int pictureValidNSAmount = 1000;

    /**
     * Tips the basket, UNKNOWN remains UNKNOWN
     *
     * @return new side pointing up
     */
    public static BasketSideUp tipBasket() {

        if (Field.currentBasketSideUp == BasketSideUp.AUDIENCE)
            currentBasketSideUp = BasketSideUp.SCORING;
        else if (currentBasketSideUp == BasketSideUp.SCORING)
            currentBasketSideUp = BasketSideUp.AUDIENCE;
        return currentBasketSideUp;
    }
}
