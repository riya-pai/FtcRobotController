package org.firstinspires.ftc.teamcode.pathing.gvf.bezier;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;

@Config
public class GVFConfig {
    public static final double PATH_FINISH_T = 0.95;
    public static final double PATH_FINISH_PERCENT = 0.95;

    public static final double[] DISTANCE_NODES = {-0.9061798459, -0.5384693101, 0.0, 0.5384693101, 0.9061798459};
    public static final double[] DISTANCE_WEIGHTS = {0.2369268851, 0.4786286705, 0.5688888889, 0.4786286705, 0.2369268851};

    public static final int closestPointSearchLimit = 5;
    public static final double closestPointSearchEpsilon = 1e-4;
    public static final int closestEpsilonStop = 15;

    public static final double POSITION_TOLERANCE = 2; //inches
    public static final double ANGLE_TOLERANCE = Math.toRadians(5); //radians

    public static final double ROBOT_MASS_KG = 4.5;
    public static double CENTRIPETAL_SCALING = 0.0014;

    public static final long PATH_TIMEOUT_MS = 5000;

    public static final double PATH_END_TIMEOUT_MS = 100;

    public static final double TRANSLATIONAL_PID_SWITCH = 4;
    public static final double DRIVE_PID_SWITCH = 20;
    public static final double HEADING_PID_SWITCH = Math.toRadians(45);

    public static final CustomPIDTriplet CUSTOM_DRIVE_TRIPLET = new CustomPIDTriplet(0.09, 0, 0);
    public static final CustomPIDTriplet CUSTOM_DRIVE_SECONDARY_TRIPLET = new CustomPIDTriplet(0.11, 0.0025, 0.0255);
    public static final CustomPIDTriplet CUSTOM_TRANSLATIONAL_TRIPLET = new CustomPIDTriplet(0.09, 0, 0);
    public static final CustomPIDTriplet CUSTOM_TRANSLATIONAL_SECONDARY_TRIPLET = new CustomPIDTriplet(0.14, 0, 0.012);
    public static final CustomPIDTriplet CUSTOM_HEADING_TRIPLET = new CustomPIDTriplet(1.1, 0, 0);
    public static final CustomPIDTriplet CUSTOM_HEADING_SECONDARY_TRIPLET = new CustomPIDTriplet(1.6, 0, 0.11);

    public static final CustomPIDController DRIVE = new CustomPIDController(CUSTOM_DRIVE_TRIPLET);
    public static final CustomPIDController DRIVE_SECONDARY = new CustomPIDController(CUSTOM_DRIVE_SECONDARY_TRIPLET).setIntegralLimit(0.1);
    public static final CustomPIDController TRANSLATIONAL = new CustomPIDController(CUSTOM_TRANSLATIONAL_TRIPLET);
    public static final CustomPIDController TRANSLATIONAL_SECONDARY = new CustomPIDController(CUSTOM_TRANSLATIONAL_SECONDARY_TRIPLET);
    public static final CustomPIDController HEADING = new CustomPIDController(CUSTOM_HEADING_TRIPLET);
    public static final CustomPIDController HEADING_SECONDARY = new CustomPIDController(CUSTOM_HEADING_SECONDARY_TRIPLET);

    public static final boolean DEBUG_MODE = false; //TODO: disable during match
    public static final boolean DRAW_PATH = false;
    public static final boolean DRAW_ROBOT = false;
    public static final boolean DRAW_POSE_HISTORY = false;
    public static final boolean DRAW_CORRECTION_VECTORS = false;
}
