package org.firstinspires.ftc.teamcode.field;

/**
 * Used To save and compute known game field state during a match
 */
public class Field {
    public enum TeamColor {RED, BLUE, UNINITIALIZED}
    public enum BasketSideUp {AUDIENCE, SCORING, UNKNOWN}

    public static TeamColor teamColor = TeamColor.UNINITIALIZED;
    public static BasketSideUp basketSideUp = BasketSideUp.UNKNOWN;

    /**
     * Tips the basket, UNKNOWN remains UNKNOWN
     * @return new side pointing up
     */
    public static BasketSideUp tipBasket(){
        if (basketSideUp == BasketSideUp.AUDIENCE)
            basketSideUp = BasketSideUp.SCORING;
        else if (basketSideUp == BasketSideUp.SCORING)
            basketSideUp = BasketSideUp.AUDIENCE;
        return basketSideUp;
    }
}
