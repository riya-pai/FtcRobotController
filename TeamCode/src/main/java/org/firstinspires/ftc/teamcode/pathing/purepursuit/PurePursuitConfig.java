package org.firstinspires.ftc.teamcode.pathing.purepursuit;

import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;

public class PurePursuitConfig {
    public static final double DRIVE_WIDTH = 13; //inches

    public static final double POSITION_TOLERANCE = 1.5; //inches
    public static final double ANGLE_TOLERANCE = Math.toRadians(5); //radians

    public static final long PATH_TIMEOUT_MS = 5000;
    public static final double PATH_END_TIMEOUT_MS = 100;

    public static final CustomPIDTriplet CUSTOM_DRIVE_TRIPLET = new CustomPIDTriplet(0.077, 0, 0.01);
    public static final CustomPIDTriplet CUSTOM_HEADING_TRIPLET = new CustomPIDTriplet(0.9, 0, 0.08);

    public static final CustomPIDController DRIVE = new CustomPIDController(CUSTOM_DRIVE_TRIPLET);
    public static final CustomPIDController HEADING = new CustomPIDController(CUSTOM_HEADING_TRIPLET);

    public static final boolean DEBUG_MODE = true; //TODO: disable during match
    public static final boolean DRAW_PATH = true;
    public static final boolean DRAW_ROBOT = true;
}
