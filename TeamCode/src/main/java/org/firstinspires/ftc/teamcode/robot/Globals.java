package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.pathing.util.PositionVelocity;

public class Globals {
    public static TeamColor TEAM_COLOR = TeamColor.NONE;
    public static TagPattern TAG_PATTERN = TagPattern.GPP;
    public static boolean IS_AUTO = false;

    public static PositionVelocity POSITIONVELOCITY_AFTER_AUTO = null;
    public static double TURRET_RESET_VAL = Double.NaN;
    public static double CAROUSEL_RESET_VAL = Double.NaN;

    public static boolean TELEOP_APEX = false;

    public enum TeamColor {
        NONE,
        BLUE,
        RED
    }

    public enum BallColor {
        GREEN,
        PURPLE,
        NONE
    }
    public enum TagPattern {
        NONE,
        PGP,
        PPG,
        GPP
    }

    public static void ResetGlobals(boolean isAuto, TeamColor teamColor) {
        TEAM_COLOR = teamColor;
        IS_AUTO = isAuto;
        TELEOP_APEX = false;
        if (isAuto) {
            POSITIONVELOCITY_AFTER_AUTO = null;
            TURRET_RESET_VAL = Double.NaN;
            CAROUSEL_RESET_VAL = Double.NaN;
            TAG_PATTERN = TagPattern.NONE;
        }
    }
}
