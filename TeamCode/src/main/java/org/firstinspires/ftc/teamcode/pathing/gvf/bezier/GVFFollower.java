package org.firstinspires.ftc.teamcode.pathing.gvf.bezier;

import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.ANGLE_TOLERANCE;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.CENTRIPETAL_SCALING;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DEBUG_MODE;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRAW_CORRECTION_VECTORS;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRAW_PATH;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRAW_POSE_HISTORY;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRAW_ROBOT;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRIVE;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRIVE_PID_SWITCH;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.DRIVE_SECONDARY;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.HEADING;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.HEADING_PID_SWITCH;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.HEADING_SECONDARY;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.PATH_FINISH_T;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.POSITION_TOLERANCE;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.ROBOT_MASS_KG;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.TRANSLATIONAL;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.TRANSLATIONAL_PID_SWITCH;
import static org.firstinspires.ftc.teamcode.pathing.gvf.GVFConfig.TRANSLATIONAL_SECONDARY;
import static org.firstinspires.ftc.teamcode.util.Util.EPSILON;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.Marker;
import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.curve.Line;
import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.path.Path;
import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.path.PathBase;
import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.path.PathChain;
import org.firstinspires.ftc.teamcode.pathing.util.Point;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;
import org.firstinspires.ftc.teamcode.pathing.util.PositionVelocity;
import org.firstinspires.ftc.teamcode.pathing.util.Vector2D;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;
import org.firstinspires.ftc.teamcode.util.debug.Drawing;
import org.firstinspires.ftc.teamcode.util.sensoraid.Sensors;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.function.DoubleSupplier;

@Config
public class GVFFollower {
    public static double kC = 0;
    public static double P = 0;
    public static double I = 0;
    public static double D = 0;
    public static double P2 = 0, I2 = 0, D2 = 0;
    private CustomPIDController tuner, tuner2;
    public static double heading = 0;
    List<Pose> poseHistory = new ArrayList<>();

    private final double headingOffset = Math.toRadians(90);

    private final double xMovement = 76.5239;
    private final double yMovement = 57.5507;
    private final double[] convertToPolar = cartesianToPolar(xMovement, -yMovement);
    private final Vector2D frontLeftVector = Vector2D.fromPolar(convertToPolar[0], convertToPolar[1]).unit();
    private final Vector2D copiedFrontLeftVector = frontLeftVector.copy();
    private final Vector2D[] mecanumVectors = new Vector2D[]{Vector2D.fromPolar(copiedFrontLeftVector.magnitude(), copiedFrontLeftVector.angle()), Vector2D.fromPolar(copiedFrontLeftVector.magnitude(), 6.283185307179586 - copiedFrontLeftVector.angle()), Vector2D.fromPolar(copiedFrontLeftVector.magnitude(), 6.283185307179586 - copiedFrontLeftVector.angle()), Vector2D.fromPolar(copiedFrontLeftVector.magnitude(), copiedFrontLeftVector.angle())};

    private final RobotHardware robot = RobotHardware.getInstance();

    private final Telemetry telemetry;
    private final FtcDashboard dashboard;

    private PathBase pathToFollow;
    private List<Marker> pathMarkers = new ArrayList<>();

    private Pose position = new Pose();
    private Vector2D velocity = new Vector2D();

    private double voltage;

    private final DoubleSupplier horizontalSupplier;
    private final DoubleSupplier verticalSupplier;

    private double closestT;
    private Point closestPoint;
    private Vector2D closestPointTangent;
    private double closestPointCurvatureInches;
    private double targetHeading;
    private double remainingLengthInches;
    private double percentCompleted;
    private boolean pathFinished;
    private boolean followerFinished;
    private Vector2D guidingVector;
    private Vector2D normalCorrection;
    private Vector2D curvatureCorrection;
    private Vector2D driveCorrection;
    private Vector2D overallCorrection;
    private Vector2D headingCorrection;
    
    private double maxPower = 1;

    public GVFFollower(DoubleSupplier horizontalSupplier, DoubleSupplier verticalSupplier, Telemetry telemetry, FtcDashboard dashboard) {
        this.horizontalSupplier = horizontalSupplier;
        this.verticalSupplier = verticalSupplier;
        this.telemetry = telemetry;
        this.dashboard = dashboard;

        tuner = new CustomPIDController(new CustomPIDTriplet(0, 0, 0));
        tuner2 = new CustomPIDController(new CustomPIDTriplet(0, 0, 0));
    }

    public void update() {
//        tuner.setCoefficients(new CustomPIDTriplet(P, I, D));
//        tuner2.setCoefficients(new CustomPIDTriplet(P2, I2, D2));
        trackOdometry();
        trackVoltage();
//        updateGainScheduling();

        if (pathToFollow == null) {robot.mecanumDrivetrain.stop(); return;}
        if (isOdometryReadingCorrupted()) {robot.mecanumDrivetrain.stop(); return;}

        pathToFollow.update(position);

        if (pathToFollow instanceof PathChain && ((PathChain) pathToFollow).currentSegmentDone() && ((PathChain) pathToFollow).hasNextPath()) {
            resetValues();
            robot.mecanumDrivetrain.stop();
            return;
        }

        closestT = pathToFollow.getClosestT();
        closestPoint = pathToFollow.getClosestPoint();
        closestPointTangent = pathToFollow.getClosestTangent().unit();
        closestPointCurvatureInches = pathToFollow.getClosestPointCurvature();
        targetHeading = pathToFollow.getTargetHeading();
        remainingLengthInches = pathToFollow.getRemainingLength();
        percentCompleted = pathToFollow.getGlobalPercentCompleted();
        pathFinished = pathToFollow.isPathFinished();
        followerFinished =
                pathFinished
                && position.distanceTo(pathToFollow.getEndPoint()) < POSITION_TOLERANCE
                && Math.abs(AngleUnit.normalizeRadians((position.getH() - pathToFollow.getEndHeading()))) < ANGLE_TOLERANCE;

        if (!pathMarkers.isEmpty()) {
            Iterator<Marker> i = pathMarkers.iterator();
            while (i.hasNext()) {
                Marker m = i.next();
                if (percentCompleted >= m.getAtPercent()) {
                    m.run();
                    i.remove();
                }
            }
        }

        curvatureCorrection = getCentripetalForceCorrection();
        normalCorrection = getNormalCorrection();
        driveCorrection = getDriveCorrection();
        headingCorrection = getHeadingCorrection();

        overallCorrection = normalCorrection.add(curvatureCorrection);
        if (overallCorrection.magnitude() > 1) {
            overallCorrection = curvatureCorrection.add(normalCorrection.mult(findNormalizingScaling(curvatureCorrection, normalCorrection)));
        }

        double[] drivePowers = getDrivePowers(overallCorrection, headingCorrection, driveCorrection, position.getH());
//        telemetry.addData("drive powers: ", Arrays.toString(drivePowers));
        robot.mecanumDrivetrain.set(drivePowers);

        if (DEBUG_MODE) {
            poseHistory.add(getPosition());

            TelemetryPacket packet = new TelemetryPacket();
            Canvas fieldOverlay = packet.fieldOverlay();
            drawRobot(fieldOverlay);
            drawPath(fieldOverlay);
            drawCorrectionVectors(fieldOverlay);
            drawPoseHistory(fieldOverlay);
//            Drawing.drawRobot(fieldOverlay, new Pose(closestPoint, 0), "Black");
            dashboard.sendTelemetryPacket(packet);
        }
    }

    private void trackOdometry() {
        PositionVelocity pinpointInfo = robot.getPinpoint().getCurrentPosition();
        position = pinpointInfo.getPosition();
        velocity = pinpointInfo.getVelocity().toVector2D();
    }

    private void trackVoltage() {
        voltage = robot.getSensorValue(Sensors.SensorType.VOLTAGE);
    }

//    private void updateGainScheduling() {
//        double input;
//        if (pathToFollow.getGainType() == GainScheduledPIDController.GainType.HORIZONTAL) input = horizontalSupplier.getAsDouble();
//        else if (pathToFollow.getGainType() == GainScheduledPIDController.GainType.VERTICAL) input = verticalSupplier.getAsDouble();
//        else if (pathToFollow.getGainType() == GainScheduledPIDController.GainType.NONE) input = 0;
//        else input = 0;
//
//        DRIVE_PID_CONTROLLER.updateGainScheduling(input, pathToFollow.getGainType());
//        TRANSLATION_PID_CONTROLLER.updateGainScheduling(input, pathToFollow.getGainType());
//        HEADING_PID_CONTROLLER.updateGainScheduling(input, pathToFollow.getGainType());
//    }

    public void setPathToFollow(PathBase path) {
        this.robot.mecanumDrivetrain.forceBrakeMode(); //TODO: careful

        this.pathToFollow = path;
        this.pathMarkers = pathToFollow.getPathMarkers();
        resetValues();
    }

    public boolean isOdometryReadingCorrupted() {
        return (Double.isNaN(position.getX()) || Double.isNaN(position.getY()) || Double.isNaN(position.getH()));
    }

    public PathBase getPathToFollow() {
        return this.pathToFollow;
    }

    private void resetValues() {
        closestT = 0;
        closestPoint = new Point();
        closestPointTangent = new Vector2D();
        closestPointCurvatureInches = 0;
        targetHeading = 0;
        remainingLengthInches = 0;
        percentCompleted = 0;
        followerFinished = false;
        pathFinished = false;
        guidingVector = new Vector2D();
        normalCorrection = new Vector2D();
        curvatureCorrection = new Vector2D();
        driveCorrection = new Vector2D();
        headingCorrection = new Vector2D();
        DRIVE.reset(); TRANSLATIONAL.reset(); HEADING.reset();
        DRIVE_SECONDARY.reset(); TRANSLATIONAL_SECONDARY.reset(); HEADING_SECONDARY.reset();
        poseHistory.clear();
    }

    public Vector2D getCentripetalForceCorrection() {
        double curvature = this.closestPointCurvatureInches;
        double magnitude = Range.clip(CENTRIPETAL_SCALING * ROBOT_MASS_KG * Math.pow(velocity.dot(closestPointTangent.unit()), 2) * curvature, -maxPower, maxPower);
        if (Double.isNaN(curvature) || Math.abs(curvature) < EPSILON || this.pathToFollow.getCurve() instanceof Line) {
//            telemetry.addLine("skipping curvature");
            return new Vector2D();
        } else {
//            return closestPointTangent.unit().rotate(Math.toRadians(90) * Math.signum(curvature)).mult(magnitude).mult(Math.signum(curvature));
            return closestPointTangent.unit().rotate(Math.toRadians(90)).mult(magnitude);
        }
    }

    public Vector2D getNormalCorrection() {
        double power;
        Vector2D translational = new Vector2D(closestPoint.getX() - position.getX(), closestPoint.getY() - position.getY());
        double projectedLength = translational.dot(closestPointTangent.unit());
        Vector2D projectedVector = closestPointTangent.mult(projectedLength);
        Vector2D correction = closestT > PATH_FINISH_T || closestT < 1 - PATH_FINISH_T ? translational : translational.subt(projectedVector);
        double correctionMagnitude = correction.magnitude();
        if (correctionMagnitude > TRANSLATIONAL_PID_SWITCH) {
            TRANSLATIONAL.updateError(correctionMagnitude);
            power = Range.clip(TRANSLATIONAL.runPIDF(), 0, maxPower);
        } else {
            TRANSLATIONAL_SECONDARY.updateError(correctionMagnitude);
            power = Range.clip(TRANSLATIONAL_SECONDARY.runPIDF(), 0, maxPower);
        }
        correction = correction.setMagnitude(power);
        return correction;
    }

    public Vector2D getDriveCorrection() {
        double power;
        Vector2D distanceVector = new Vector2D(pathToFollow.getEndPoint().getX() - position.getX(), pathToFollow.getEndPoint().getY() - position.getY());
        double endDistance = pathToFollow.getCurve().getEndTangent().dot(distanceVector);
        double sign = Math.signum(endDistance);
        double error = pathFinished ? Math.abs(endDistance) : remainingLengthInches;
        Vector2D correction;
        if (pathFinished) {
            correction = Vector2D.fromPolar(1, sign < 0 ? closestPointTangent.angle() + Math.toRadians(180) : closestPointTangent.angle());
        } else {
            correction = Vector2D.fromPolar(1, closestPointTangent.angle());
        }
        if (Math.abs(error) > DRIVE_PID_SWITCH) {
            DRIVE.updateError(error);
            power = Range.clip(DRIVE.runPIDF(), 0, maxPower);
        } else {
            DRIVE_SECONDARY.updateError(error);
            power = Range.clip(DRIVE_SECONDARY.runPIDF(), 0, maxPower);
        }
        correction = correction.setMagnitude(power);
        return correction;
    }

    public Vector2D getHeadingCorrection() {
        double power;
        double headingError = AngleUnit.normalizeRadians(targetHeading - position.getH()); //Util.getTurnDirection(targetHeading, position.getH()) * Util.smallestAngleDifference(targetHeading, position.getH());
        if (Math.abs(headingError) > HEADING_PID_SWITCH) {
            HEADING.updateError(headingError);
            power = Range.clip(HEADING.runPIDF(), -maxPower, maxPower);
        } else {
            HEADING_SECONDARY.updateError(headingError);
            power = Range.clip(HEADING_SECONDARY.runPIDF(), -maxPower, maxPower);
        }
        return Vector2D.fromPolar(power, position.getH() + headingOffset);
    }
    
    public void setMaxPower(double power) {
        this.maxPower = power;
    }

    public Vector2D getGuidingVector() {
        return this.guidingVector;
    }

    public Vector2D getTangentVector() {
        return this.closestPointTangent.unit();
    }

    public Vector2D getCurvatureVector() {
        return this.curvatureCorrection;
    }

    public Vector2D getNormalVector() {
        return this.normalCorrection;
    }

    public Vector2D getOverallCorrectionVector() {
        return this.overallCorrection;
    }

    public Pose getPosition() {
        return this.position;
    }

    public boolean isFollowerFinished() {
        return this.followerFinished;
    }

    public void showTelemetry() {
        telemetry.addLine();
        telemetry.addLine("--- GVF Info ---");
        telemetry.addData("Target Heading: ", Math.toDegrees(targetHeading));
        telemetry.addData("Position: ", "X: %.7f, Y: %.7f, H: %.7f, %.7f", position.getX(), position.getY(), position.getH(), Math.toDegrees(position.getH()));
//        telemetry.addData("Velocity Magnitude: ", "X: %.7f, Y: %.7f", velocity.getX(), velocity.getY());
//        telemetry.addData("Closest T: ", closestT);
//        telemetry.addData("Curvature: ", closestPointCurvatureInches);
//        telemetry.addData("Closest Point Tangent: ", "X: %.3f, Y: %.3f", closestPointTangent.getX(), closestPointTangent.getY());
//        telemetry.addData("Normal Correction: ", "X: %.7f., Y: %.7f, Mag: %.7f", normalCorrection.getX(), normalCorrection.getY(), normalCorrection.magnitude());
//        telemetry.addData("Tangent Correction: ", "X: %.7f., Y: %.7f, Mag: %.7f", driveCorrection.getX(), driveCorrection.getY(), driveCorrection.magnitude());
//        telemetry.addData("Curvature Correction: ", "X: %.7f., Y: %.7f, Mag: %.7f", curvatureCorrection.getX(), curvatureCorrection.getY(), curvatureCorrection.magnitude());
//        telemetry.addData("Target Heading:", "H: %.7f, %.7f", targetHeading, Math.toDegrees(targetHeading));
//        telemetry.addData("Remaining Length: ", remainingLengthInches);
//        telemetry.addData("Percent Completed: ", percentCompleted);
//        telemetry.addData("Follower Finished: ", followerFinished);
//        telemetry.addData("Path Finished", pathFinished);
//        telemetry.addData("Guiding Vector2D", "X: %.7f, Y: %.7f", guidingVector.getX(), guidingVector.getY());
//        if (pathToFollow instanceof PathChain) {telemetry.addData("Current Path Index", ((PathChain) pathToFollow).getCurrentPathIndex());}
//        telemetry.addData("Path Type: ", pathToFollow instanceof Path ? "PATH" : "PATH CHAIN");
//        telemetry.addData("Curve Type: ", pathToFollow.getCurve() instanceof Line ? "LINE" : "BEZIER");
        telemetry.addData("Positional ", "Error: %.7f, Tolerance: %.7f", position.distanceTo(pathToFollow.getEndPoint()), POSITION_TOLERANCE);
        telemetry.addData("Angular ", "Error, %.7f, Tolerance: %.7f", Math.abs(AngleUnit.normalizeRadians((position.getH() - pathToFollow.getEndHeading()))), ANGLE_TOLERANCE);
        telemetry.addData("Voltage: ", voltage);
    }

    private double findNormalizingScaling(Vector2D staticVector, Vector2D variableVector) {
        double a = Math.pow(variableVector.getX(), 2.0) + Math.pow(variableVector.getY(), 2.0);
        double b = staticVector.getX() * variableVector.getX() + staticVector.getY() * variableVector.getY();
        double c = Math.pow(staticVector.getX(), 2.0) + Math.pow(staticVector.getY(), 2.0) - Math.pow(1, 2.0);
        return (-b + Math.sqrt(Math.pow(b, 2.0) - a * c)) / a;
    }

    public double[] getDrivePowers(Vector2D correctivePower, Vector2D headingPower, Vector2D pathingPower, double robotHeading) {
        robotHeading = robotHeading + headingOffset;
        if (correctivePower.magnitude() > this.maxPower) {
            correctivePower = correctivePower.setMagnitude(maxPower);
        }

        if (headingPower.magnitude() > maxPower) {
            headingPower = headingPower.setMagnitude(maxPower);
        }

        if (pathingPower.magnitude() > maxPower) {
            pathingPower = pathingPower.setMagnitude(maxPower);
        }

        double[] wheelPowers = new double[4];
        Vector2D[] mecanumVectorsCopy = new Vector2D[4];
        Vector2D[] truePathingVectors = new Vector2D[2];
        if (correctivePower.magnitude() == maxPower) {
            truePathingVectors[0] = correctivePower.copy();
            truePathingVectors[1] = correctivePower.copy();
        } else {
            Vector2D leftSideVector = correctivePower.subt(headingPower);
            Vector2D rightSideVector = correctivePower.add(headingPower);
            if (!(leftSideVector.magnitude() > maxPower) && !(rightSideVector.magnitude() > maxPower)) {
                Vector2D leftSideVectorWithPathing = leftSideVector.add(pathingPower);
                Vector2D rightSideVectorWithPathing = rightSideVector.add(pathingPower);
                if (!(leftSideVectorWithPathing.magnitude() > maxPower) && !(rightSideVectorWithPathing.magnitude() > maxPower)) {
                    truePathingVectors[0] = leftSideVectorWithPathing.copy();
                    truePathingVectors[1] = rightSideVectorWithPathing.copy();
                } else {
                    double pathingScalingFactor = Math.min(this.findNormalizingScaling(leftSideVector, pathingPower), this.findNormalizingScaling(rightSideVector, pathingPower));
                    truePathingVectors[0] = leftSideVector.add(pathingPower.mult(pathingScalingFactor));
                    truePathingVectors[1] = rightSideVector.add(pathingPower.mult(pathingScalingFactor));
                }
            } else {
                double headingScalingFactor = Math.min(this.findNormalizingScaling(correctivePower, headingPower), this.findNormalizingScaling(correctivePower, headingPower.mult(-1.0)));
                truePathingVectors[0] = correctivePower.subt(headingPower.mult(headingScalingFactor));
                truePathingVectors[1] = correctivePower.add(headingPower.mult(headingScalingFactor));
            }
        }

        truePathingVectors[0] = truePathingVectors[0].mult(2.0);
        truePathingVectors[1] = truePathingVectors[1].mult(2.0);

        for(int i = 0; i < mecanumVectorsCopy.length; ++i) {
            mecanumVectorsCopy[i] = this.mecanumVectors[i].copy();
            mecanumVectorsCopy[i] = mecanumVectorsCopy[i].copy().rotateVector(robotHeading);
        }

        wheelPowers[0] = (mecanumVectorsCopy[1].getX() * truePathingVectors[0].getY() - truePathingVectors[0].getX() * mecanumVectorsCopy[1].getY()) / (mecanumVectorsCopy[1].getX() * mecanumVectorsCopy[0].getY() - mecanumVectorsCopy[0].getX() * mecanumVectorsCopy[1].getY());
        wheelPowers[1] = (mecanumVectorsCopy[0].getX() * truePathingVectors[0].getY() - truePathingVectors[0].getX() * mecanumVectorsCopy[0].getY()) / (mecanumVectorsCopy[0].getX() * mecanumVectorsCopy[1].getY() - mecanumVectorsCopy[1].getX() * mecanumVectorsCopy[0].getY());
        wheelPowers[2] = (mecanumVectorsCopy[3].getX() * truePathingVectors[1].getY() - truePathingVectors[1].getX() * mecanumVectorsCopy[3].getY()) / (mecanumVectorsCopy[3].getX() * mecanumVectorsCopy[2].getY() - mecanumVectorsCopy[2].getX() * mecanumVectorsCopy[3].getY());
        wheelPowers[3] = (mecanumVectorsCopy[2].getX() * truePathingVectors[1].getY() - truePathingVectors[1].getX() * mecanumVectorsCopy[2].getY()) / (mecanumVectorsCopy[2].getX() * mecanumVectorsCopy[3].getY() - mecanumVectorsCopy[3].getX() * mecanumVectorsCopy[2].getY());

        double voltageScale = 12.0 / voltage;
        for (int i = 0; i < 4; i++) wheelPowers[i] *= voltageScale;

        double wheelPowerMax = Math.max(Math.max(Math.abs(wheelPowers[0]), Math.abs(wheelPowers[1])), Math.max(Math.abs(wheelPowers[2]), Math.abs(wheelPowers[3])));
        if (wheelPowerMax > maxPower) {
            wheelPowers[0] = wheelPowers[0] / wheelPowerMax * maxPower;
            wheelPowers[1] = wheelPowers[1] / wheelPowerMax * maxPower;
            wheelPowers[2] = wheelPowers[2] / wheelPowerMax * maxPower;
            wheelPowers[3] = wheelPowers[3] / wheelPowerMax * maxPower;
        }

        return wheelPowers;
    }

    private double[] cartesianToPolar(double x, double y) {
        double r = Math.hypot(x, y);
        double theta = Math.atan2(y, x);
        if (theta < 0) theta += 2 * Math.PI;
        return new double[]{r, theta};
    }

    private void drawPath(Canvas fieldOverlay) {
        if (!DRAW_PATH) {return;}
        if (robot.gvfFollower.getPathToFollow() instanceof Path) {
            Drawing.drawCurve(fieldOverlay, robot.gvfFollower.getPathToFollow().getCurve(), "Green");
        } else {
            PathChain chain = (PathChain) robot.gvfFollower.getPathToFollow();
            for (int i = 0; i < chain.getNumberPaths(); i++) {
                Drawing.drawCurve(fieldOverlay, chain.getCurve(i), "Green");
            }
        }
    }

    private void drawRobot(Canvas fieldOverlay) {
        if (!DRAW_ROBOT) {return;}
        Drawing.drawRobot(fieldOverlay, robot.gvfFollower.getPosition(), "Red");
    }

    private void drawPoseHistory(Canvas fieldOverlay) {
        if (!DRAW_POSE_HISTORY) {return;}
        Drawing.drawPoseHistory(fieldOverlay, poseHistory, "Gray");
    }

    private void drawCorrectionVectors(Canvas fieldOverlay) {
        if (!DRAW_CORRECTION_VECTORS) {return;}
        Drawing.drawLine(fieldOverlay, robot.gvfFollower.getPosition(), robot.gvfFollower.getTangentVector(), "Cyan", robot.gvfFollower.getTangentVector().magnitude() * 50);
        Drawing.drawLine(fieldOverlay, robot.gvfFollower.getPosition(), robot.gvfFollower.getCurvatureVector(), "Yellow", robot.gvfFollower.getCurvatureVector().magnitude() * 50);
        Drawing.drawLine(fieldOverlay, robot.gvfFollower.getPosition(), robot.gvfFollower.getNormalVector(), "Black", robot.gvfFollower.getNormalVector().magnitude() * 50);
        Drawing.drawLine(fieldOverlay, robot.gvfFollower.getPosition(), robot.gvfFollower.getOverallCorrectionVector(), "White", robot.gvfFollower.getOverallCorrectionVector().magnitude() * 50);
    }
}
