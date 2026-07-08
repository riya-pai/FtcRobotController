package org.firstinspires.ftc.teamcode.robot.localizer;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;
import org.firstinspires.ftc.teamcode.pathing.util.PositionVelocity;
import org.firstinspires.ftc.teamcode.pathing.util.Vector2D;
import org.firstinspires.ftc.teamcode.robot.Globals;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.util.sensoraid.SensorValues;
import org.firstinspires.ftc.teamcode.util.sensoraid.Sensors;
import org.firstinspires.ftc.teamcode.util.system.SubsystemCore;

public class PinpointLocalizer extends SubsystemCore {
    private final RobotHardware robot = RobotHardware.getInstance();
    private final GoBildaPinpointDriver pinpoint;

    private final DistanceUnit distanceUnit;
    private final AngleUnit angleUnit;

    private final Telemetry telemetry;

    private PositionVelocity currentPosition = new PositionVelocity(new Pose(), new Pose());

    //gobilda pods
    public PinpointLocalizer(HardwareMap hardwareMap,
                             double offset1, double offset2,
                             GoBildaPinpointDriver.GoBildaOdometryPods resolution,
                             GoBildaPinpointDriver.EncoderDirection dir1,
                             GoBildaPinpointDriver.EncoderDirection dir2,
                             DistanceUnit distanceUnit, AngleUnit angleUnit,
                             Telemetry telemetry) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(offset1, offset2, DistanceUnit.MM);
        pinpoint.setEncoderResolution(resolution);
        pinpoint.setEncoderDirections(dir1, dir2);
        this.distanceUnit = distanceUnit; this.angleUnit = angleUnit;
        this.telemetry = telemetry;

        reset();

        robot.sensorValues.addSensor(Sensors.SensorType.ODOMETRY,
                new SensorValues.Sensor<>(() -> {
                    pinpoint.update();
                    Pose position = getPinpointPosition();
                    Pose velocity = new Pose(getPinpointVelocity(), getPinpointHeadingVelocity());
                    return new PositionVelocity(position, velocity);
                }, 0));
    }

    //other pods
    public PinpointLocalizer(HardwareMap hardwareMap,
                             double offset1, double offset2,
                             double ticksPer, DistanceUnit measuredUnit,
                             GoBildaPinpointDriver.EncoderDirection dir1,
                             GoBildaPinpointDriver.EncoderDirection dir2,
                             DistanceUnit distanceUnit, AngleUnit angleUnit, Telemetry telemetry) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(offset1, offset2, DistanceUnit.MM);
        pinpoint.setEncoderResolution(ticksPer, measuredUnit);
        pinpoint.setEncoderDirections(dir1, dir2);
        this.distanceUnit = distanceUnit; this.angleUnit = angleUnit;
        this.telemetry = telemetry;

        reset();
    }

    public void setPinpointPosition(Pose pose) {
        pinpoint.setPosition(new Pose2D(distanceUnit, pose.getX(), pose.getY(), angleUnit, pose.getH()));
    }

    public double getPinpointHeading() {
        double heading = pinpoint.getHeading(angleUnit);
        return heading < -Math.PI ? heading + 2 * Math.PI : heading;
    }

    public double getPinpointHeadingVelocity() {
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    public Pose getPinpointPosition() {
        double heading = pinpoint.getHeading(angleUnit);
        return new Pose(-pinpoint.getPosY(distanceUnit), pinpoint.getPosX(distanceUnit), heading < -Math.PI ? heading + 2 * Math.PI : heading);
    }

    public Pose getUnrotatedPinpointPosition() {
        double heading = pinpoint.getHeading(angleUnit);
        return new Pose(pinpoint.getPosX(distanceUnit), pinpoint.getPosY(distanceUnit), heading < -Math.PI ? heading + 2 * Math.PI : heading);
    }

    public Vector2D getPinpointVelocity() {
//        return new Vector2D(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
        return new Vector2D(-pinpoint.getVelY(DistanceUnit.INCH), pinpoint.getVelX(DistanceUnit.INCH));
    }

    public Pose getPinpointVel() {
        return new Pose(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH), pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
    }

    @Override
    public void read() {
        robot.sensorValues.update(Sensors.SensorType.ODOMETRY);
        currentPosition = robot.sensorValues.get(Sensors.SensorType.ODOMETRY);
        telemetry.addLine();
        telemetry.addLine("--- Odometry Info ---");
        telemetry.addData("Position: ", currentPosition.getPosition().toString());
        telemetry.addData("Velocity: ", currentPosition.getVelocity().toString());
        if (Globals.IS_AUTO) {Globals.POSITIONVELOCITY_AFTER_AUTO = currentPosition;}
        else {Globals.POSITIONVELOCITY_AFTER_AUTO = null;}
    }

    public void readHeading() {pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);}

    @Override
    public void periodic() {

    }

    @Override
    public void write() {

    }

    @Override
    public void reset() {
        pinpoint.recalibrateIMU();
    }

    public PositionVelocity getCurrentPosition() {
        return currentPosition;
    }

    public boolean isDataCorrupted() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
    }

    public GoBildaPinpointDriver.DeviceStatus status() {
        return pinpoint.getDeviceStatus();
    }
}
