package org.firstinspires.ftc.teamcode.robot;
import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pathing.gvf.GVFFollower;
import org.firstinspires.ftc.teamcode.robot.drivetrain.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.robot.localizer.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.robot.localizer.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.robot.subsystems.CarouselSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.HangSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.sensoraid.SensorValues;
import org.firstinspires.ftc.teamcode.util.sensoraid.Sensors;

import java.util.List;

public class RobotHardware {
    private static RobotHardware instance = null;

    private double voltage;

    private List<LynxModule> modules;

    public SensorValues sensorValues;

    public MecanumDrivetrain mecanumDrivetrain;
    public PinpointLocalizer pinpointLocalizer;
    //    public ApriltagSubsystem apriltagSubsystem;
    public ShooterSubsystem shooterSubsystem;
    public TurretSubsystem turretSubsystem;
    public CarouselSubsystem carouselSubsystem;
//    public HangSubsystem hangSubsystem;

    public Telemetry telemetry;

    public GVFFollower gvfFollower;

    public static synchronized RobotHardware getInstance() {
        if (instance == null) {
            instance = new RobotHardware();
        }
        return instance;
    }

    public void init(HardwareMap hardwareMap, boolean brakeDrivetrain, Telemetry telemetry, FtcDashboard dashboard) {
        modules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule m : modules) {
            m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        this.telemetry = telemetry;

        sensorValues = new SensorValues(); //TODO: add sensor reading later
        sensorValues.addSensor(Sensors.SensorType.VOLTAGE,
                new SensorValues.Sensor<Object>(() -> {voltage = hardwareMap.voltageSensor.iterator().next().getVoltage(); return voltage;}, 1000));

        mecanumDrivetrain = new MecanumDrivetrain(hardwareMap, brakeDrivetrain);
        pinpointLocalizer = new PinpointLocalizer(
                hardwareMap,
                155.20296, 50.119675,//155.20296, 50.119675,
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                DistanceUnit.INCH, AngleUnit.RADIANS,
                telemetry);
//        apriltagSubsystem = new ApriltagSubsystem(hardwareMap, telemetry);
        shooterSubsystem = new ShooterSubsystem(hardwareMap, telemetry);
        turretSubsystem = new TurretSubsystem(hardwareMap, telemetry);
        carouselSubsystem = new CarouselSubsystem(hardwareMap, telemetry);
//        hangSubsystem = new HangSubsystem(hardwareMap, telemetry);

        gvfFollower = new GVFFollower(() -> 0, () -> 0, telemetry, dashboard); //TODO: add encoder supplier later, find crash issue
    }

    public void read() {
        sensorValues.update(Sensors.SensorType.VOLTAGE);
        pinpointLocalizer.read();
        shooterSubsystem.read();
        turretSubsystem.read();
        carouselSubsystem.read();
//        hangSubsystem.read();
//        apriltagSubsystem.read();
    }

    public void periodic(boolean manualTurret) {
        shooterSubsystem.periodic();
        if (!manualTurret){
            turretSubsystem.periodic();
        }
        else{
            turretSubsystem.manualPeriodic();
        }
        carouselSubsystem.periodic();
        hangSubsystem.periodic();
    }

    public void write() {
        mecanumDrivetrain.write();
        shooterSubsystem.write();
        turretSubsystem.write();
        carouselSubsystem.write();
//        hangSubsystem.write();
    }

    public void reset() {
//        mecanumDrivetrain.reset();
//        pinpointLocalizer.reset();
////        shooterSubsystem.reset();
////        turretSubsystem.reset();
////        carouselSubsystem.reset();
    }

    public void clearBulkCache() {
        for (LynxModule m : modules) {
            m.clearBulkCache();
        }
    }

    public void killInstance() {
        instance = null;
    }

    public PinpointLocalizer getPinpoint() {
        return this.pinpointLocalizer;
    }

    public double getVoltage(){
        return voltage;
    }

    public <T> T getSensorValue(Sensors.SensorType sensor) {
        return sensorValues.get(sensor);
    }
}

