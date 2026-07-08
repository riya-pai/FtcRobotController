package org.firstinspires.ftc.teamcode.robot;

public class Util {
    public static final double EPSILON = 1e-6;
    public static boolean epsilonEquals(double val1, double val2) {
        return Math.abs(val1 - val2) < EPSILON;
    }

    private static double normalizeAngle(double angleRadians) {
        double angle = angleRadians % (2*Math.PI);
        if (angle < 0) {
            return angle + 2*Math.PI;
        }
        return angle;
    }

    public static double getTurnDirection(double endHeading, double startHeading) {
        if (normalizeAngle(endHeading - startHeading) >= 0 && normalizeAngle(endHeading - startHeading) <= Math.PI) {
            return 1;
        }
        return -1;
    }

    public static double smallestAngleDifference(double endHeading, double startHeading) {
        return Math.min(normalizeAngle(endHeading - startHeading), normalizeAngle(startHeading - endHeading));
    }
}


