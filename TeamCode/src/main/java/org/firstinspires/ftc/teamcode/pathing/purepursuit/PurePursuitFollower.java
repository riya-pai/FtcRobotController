package org.firstinspires.ftc.teamcode.pathing.purepursuit;

import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.ANGLE_TOLERANCE;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.DEBUG_MODE;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.DRAW_PATH;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.DRAW_ROBOT;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.DRIVE;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.HEADING;
import static org.firstinspires.ftc.teamcode.pathing.purepursuit.PurePursuitConfig.POSITION_TOLERANCE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.util.debug.Drawing;

import java.util.Arrays;

public class PurePursuitFollower {
    private final RobotHardware robot = RobotHardware.getInstance();

    private Pose position = new Pose();
    private Pose velocity = new Pose();
    private double voltage = 12;

    private boolean pathFinished = false;
    private boolean extendedFinished = false;
    private boolean followerFinished = false;

    PurePursuitPath pathToFollow = null;

    private final Telemetry telemetry;
    private final FtcDashboard dashboard;

    public PurePursuitFollower(Telemetry telemetry, FtcDashboard dashboard) {
        this.telemetry = telemetry;
        this.dashboard = dashboard;
    }

    public void update() {
        trackOdometry();
        trackVoltage();

//        if (pathToFollow == null) {robot.sixWheelDrivetrain.stop(); return;}
//        if (isOdometryReadingCorrupted()) {robot.sixWheelDrivetrain.stop(); return;}
//        if (followerFinished) {robot.sixWheelDrivetrain.stop(); return;}

        pathFinished = pathToFollow.isPathFinished();
        extendedFinished = pathToFollow.isExtendedFinished();

        PurePursuitPath.PurePursuitTarget target;

        if (!pathFinished) {
            target = pathToFollow.update(position);
        } else {
            target = pathToFollow.updateExtendedSegment(position);
        }
        telemetry.addData("Intersection: ", "X: %.5f, Y: %.5f", pathToFollow.intersection.getX(), pathToFollow.intersection.getY());
//        target = pathToFollow.update(position);

        pathFinished = pathToFollow.isPathFinished();
        int linearSign = pathToFollow.getTargetDirection() == PurePursuitPath.Direction.FORWARD ? 1 : -1;
        //TODO: move to constants
        followerFinished = (pathFinished && pathToFollow.getEndPoint().subt(position).toVector2D().magnitude() < POSITION_TOLERANCE
                && Math.abs(pathToFollow.getEndHeading() - position.getH()) < ANGLE_TOLERANCE);

        double distanceError = target.getDistanceError();
        double targetAngle = target.getTargetAngle();
        telemetry.addData("distance error", distanceError);
        telemetry.addData("OG target angle", Math.toDegrees(targetAngle));

        if(targetAngle - position.getH() > Math.PI) targetAngle -= 2 * Math.PI;
        if(targetAngle - position.getH() < -Math.PI) targetAngle += 2 * Math.PI;
        double headingError = targetAngle - position.getH();

        telemetry.addData("target Angle", Math.toDegrees(targetAngle));
        telemetry.addData("angle error", Math.toDegrees(headingError));
        telemetry.addData("linear multiplier", linearSign);
        telemetry.addData("target direction", pathToFollow.getTargetDirection().toString());
        telemetry.addData("path direction", pathToFollow.getPathDirection().toString());
        DRIVE.updateError(distanceError);
        HEADING.updateError(headingError);

        double linearPower = Range.clip(linearSign * DRIVE.runPIDF(), -1, 1);
        double headingPower = -Range.clip(HEADING.runPIDF(), -1, 1);

        double[] drivePowers = getDrivePowers(headingPower, linearPower);
        telemetry.addData("drive powers", Arrays.toString(drivePowers));
//        robot.sixWheelDrivetrain.set(linearPower, headingPower);
//        robot.sixWheelDrivetrain.setDirect(drivePowers[0], drivePowers[1]);

        if (DEBUG_MODE) {
//            poseHistory.add(getPosition());

            TelemetryPacket packet = new TelemetryPacket();
            Canvas fieldOverlay = packet.fieldOverlay();
            drawRobot(fieldOverlay);
            drawPurePursuit(fieldOverlay);
//            drawCorrectionVectors(fieldOverlay);
//            drawPoseHistory(fieldOverlay);
            dashboard.sendTelemetryPacket(packet);
        }
    }

    public void setPathToFollow(PurePursuitPath path) {
        this.pathToFollow = path;
        pathFinished = false;
        extendedFinished = false;
        followerFinished = false;
    }

    private void trackOdometry() {
        position = robot.getPinpoint().getPinpointPosition();
        velocity = new Pose(robot.getPinpoint().getPinpointVelocity().getAsPoint(), robot.getPinpoint().getPinpointHeadingVelocity());
    }

    private void trackVoltage() {
        voltage = robot.getVoltage();
    }

    public boolean isOdometryReadingCorrupted() {
        return (Double.isNaN(position.getX()) || Double.isNaN(position.getY()) || Double.isNaN(position.getH()));
    }

    public PurePursuitPath getPathToFollow() {
        return this.pathToFollow;
    }

    private double[] getDrivePowers(double heading, double drive) {
        double[] wheelPowers = new double[2];
        double[] truePathingPowers = new double[2];
        if (Math.abs(heading) > 1) {
            heading = Math.signum(heading) * 1;
        }
        if (Math.abs(heading) > 1) {
            drive = Math.signum(drive) * 1;
        }

        double leftSide = heading;
        double rightSide = -heading;

        if (!(Math.abs(leftSide) > 1) && !(Math.abs(rightSide) > 1)) {
            double leftWithPathing = drive + leftSide;
            double rightWithPathing = drive + rightSide;
            if (!(Math.abs(leftWithPathing) > 1) && !(Math.abs(rightWithPathing) > 1)) {
                truePathingPowers[0] = leftWithPathing;
                truePathingPowers[1] = rightWithPathing;
            } else {
                double driveScale = (1 - Math.abs(heading)) / Math.abs(drive);
                truePathingPowers[0] = drive * driveScale + leftSide;
                truePathingPowers[1] = drive * driveScale - leftSide;
            }
        } else {
            truePathingPowers[0] = leftSide;
            truePathingPowers[1] = rightSide;
        }

        wheelPowers[0] = truePathingPowers[0];
        wheelPowers[1] = truePathingPowers[1];

        double voltageScale = 12 / voltage;
        for (int i = 0; i < 2; i++) wheelPowers[i] *= voltageScale;

        double wheelPowerMax = Math.max(Math.abs(wheelPowers[0]), Math.abs(wheelPowers[1]));
        if (wheelPowerMax > 1) {
            wheelPowers[0] = wheelPowers[0] / wheelPowerMax;
            wheelPowers[1] = wheelPowers[1] / wheelPowerMax;
        }

        return wheelPowers;
    }

    private void drawPurePursuit(Canvas fieldOverlay) {
        if (!DRAW_PATH) {
            return;
        }
        Drawing.drawPurePursuit(fieldOverlay, pathToFollow.getCurrentPath(), "Green");
    }

    private void drawRobot(Canvas fieldOverlay) {
        if (!DRAW_ROBOT) {
            return;
        }
        Drawing.drawRobot(fieldOverlay, position, "Red");
    }
}
