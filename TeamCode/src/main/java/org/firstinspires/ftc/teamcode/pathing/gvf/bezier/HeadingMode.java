package org.firstinspires.ftc.teamcode.pathing.gvf.bezier;

import static org.firstinspires.ftc.teamcode.util.Util.getTurnDirection;
import static org.firstinspires.ftc.teamcode.util.Util.smallestAngleDifference;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pathing.util.Vector2D;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

public class HeadingMode {
    protected enum HeadingType {
        CONSTANT,
        TANGENT,
        LINEAR,
        TANGENT_THEN_CONSTANT,
        AUTOMATIC_TANGENT
    }

    private HeadingType type;
    private double start, end;
    private boolean reverseTangent;
    private double headingSwitchPercent;

//    public HeadingMode(double start, double end) {
//        this.start = start;
//        this.end = end;
//    }

    public HeadingMode setConstantHeading(double start, double end) {
        this.type = HeadingType.CONSTANT;
        this.start = start;
        this.end = end;
        return this;
    }

    public HeadingMode setTangentHeading(boolean reversed) {
        this.type = HeadingType.TANGENT;
        this.reverseTangent = reversed;
        return this;
    }

    public HeadingMode setLinearHeading(double start, double end) {
        this.type = HeadingType.LINEAR;
        this.start = start;
        this.end = end;
        return this;
    }

    public HeadingMode setTangentConstantHeading(double end, boolean reversed, double headingSwitchPercent) {
        this.type = HeadingType.TANGENT_THEN_CONSTANT;
        this.end = end;
        this.reverseTangent = reversed;
        this.headingSwitchPercent = headingSwitchPercent;
        return this;
    }

    public HeadingMode setAutomaticTangentHeading() {
        this.type = HeadingType.AUTOMATIC_TANGENT;
        return this;
    }

    public double calculateTargetHeading(double percentCompleted, Vector2D closestPointTangent, double robotHeading) {
        double forwardAngle =  -closestPointTangent.atan();
        RobotHardware.getInstance().telemetry.addData("forward angle: ", forwardAngle);
        double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);
        double automaticAngle = Math.abs(AngleUnit.normalizeRadians(robotHeading - forwardAngle)) <
                Math.abs(AngleUnit.normalizeRadians(robotHeading - backwardAngle)) ?
                forwardAngle : backwardAngle;
        switch (type) {
            case CONSTANT:
                return end;
            case TANGENT:
                if (reverseTangent) {
                    return backwardAngle;
                } else {
                    return forwardAngle;
                }
            case LINEAR:
                return AngleUnit.normalizeRadians(start + getTurnDirection(end, start) * smallestAngleDifference(end, start) * (percentCompleted));
            case TANGENT_THEN_CONSTANT:
                if (percentCompleted > headingSwitchPercent) {
                    return end;
                } else if (reverseTangent) {
                    return backwardAngle;
                } else {
                    return forwardAngle;
                }
            case AUTOMATIC_TANGENT:
                return automaticAngle;
            default:
                return end;
        }
    }
}
