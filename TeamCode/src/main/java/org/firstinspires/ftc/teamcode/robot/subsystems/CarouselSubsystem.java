package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.firstinspires.ftc.teamcode.robot.Globals.TeamColor.NONE;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.Globals;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.util.actuator.CRServoActuator;
import org.firstinspires.ftc.teamcode.util.actuator.MotorActuator;
import org.firstinspires.ftc.teamcode.util.actuator.ServoActuator;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;
import org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff.AbsoluteAnalogEncoder;
import org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff.WRevColorSensor;
import org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff.WServo;
import org.firstinspires.ftc.teamcode.util.sensoraid.SensorValues;
import org.firstinspires.ftc.teamcode.util.sensoraid.Sensors;
import org.firstinspires.ftc.teamcode.util.system.SubsystemCore;

public class CarouselSubsystem extends SubsystemCore {
    private final RobotHardware robot = RobotHardware.getInstance();
    private final Telemetry telemetry;
    public final CRServoActuator carouselActuator;
    public final AbsoluteAnalogEncoder carouselAnalog;
    public final MotorActuator intakeActuator;
    public final WRevColorSensor colorSensor1, colorSensor2, colorSensor3;
    public final ServoActuator blockerActuator;
    public final ServoActuator transferActuator;

    private CarouselMode carouselMode = CarouselMode.STOP;
    private IntakeMode intakeMode = IntakeMode.STOP;
    private TransferMode transferMode = TransferMode.UP;
    private BlockerMode blockerMode = BlockerMode.UP;

    public final CarouselSection carouselSection1 = new CarouselSection(0),
            carouselSection2 = new CarouselSection(240),
            carouselSection3 = new CarouselSection(120);


    public enum CarouselMode {
        STOP,
        TRANSFER,
        TRANSFER_SLOW,
        PID
    }

    public enum IntakeMode {
        STOP,
        INTAKE,
        INTAKE_SLOW,
        OUTTAKE,
        OUTTAKE_SLOW
    }

    public enum TransferMode {
        UP,
        DOWN
    }

    public enum BlockerMode {
        UP,
        DOWN
    }


    public CarouselSubsystem(Telemetry telemetry, HardwareMap hardwareMap) {
        this.telemetry = telemetry;
        colorSensor1 = hardwareMap.get(WRevColorSensor.class, "colorSensor1");
        colorSensor2 = hardwareMap.get(WRevColorSensor.class, "colorsensor2");
        colorSensor3 = hardwareMap.get(WRevColorSensor.class, "colorSensor3");
        CRServo carouselFront = hardwareMap.get(CRServo.class, "carouselFront");
        CRServo carouselBack = hardwareMap.get(CRServo.class, "carouselBack");
        carouselFront.setDirection(DcMotorSimple.Direction.REVERSE);
        carouselBack.setDirection(DcMotorSimple.Direction.REVERSE);
        carouselActuator = new CRServoActuator(carouselFront, carouselBack)
                .setErrorTolerance(15)
                .setFeedfoward(0.02)
                .setPIDController(new CustomPIDController(new CustomPIDTriplet(0.0027, 0, 0.00015)));
        AnalogInput analog = hardwareMap.get(AnalogInput.class, "carouselAnalog");
        carouselAnalog = new AbsoluteAnalogEncoder(analog);
        carouselAnalog.setInverted(true);
        carouselAnalog.zero(4.421);

        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeActuator = new MotorActuator(intake);


        WServo blocker = hardwareMap.get(WServo.class, "block");
        blockerActuator = new ServoActuator(block);

        WServo transfer = hardwareMap.get(WServo.class, "transfer");
        transferActuator = new ServoActuator(transfer);

        DigitalChannel proximity = hardwareMap.get(DigitalChannel.class, "proximity");

        robot.sensorValues.addSensor(Sensors.SensorType.INTAKE_PROXIMITY,
                new SensorValues.Sensor<Object>(() -> !proximity.getState(), 0));

        robot.sensorValues.addSensor(Sensors.SensorType.CAROUSEL,
                new SensorValues.Sensor<>(() -> Math.toDegrees(carouselAnalog.getCurrentPosition()), 0));

        robot.sensorValues.addSensor(Sensors.SensorType.COLOR_1,
                new SensorValues.Sensor<Object>(() -> {
                    colorSensor1.update();
                    return getBallColor(colorSensor1.getRed(), colorSensor1.getGreen(), colorSensor1.getBlue());
                }, 0));

        robot.sensorValues.addSensor(Sensors.SensorType.COLOR_2,
                new SensorValues.Sensor<Object>(() -> {
                    colorSensor2.update();
                    return getBallColor(colorSensor2.getRed(), colorSensor2.getGreen(), colorSensor2.getBlue());
                }, 0));
        robot.sensorValues.addSensor(Sensors.SensorType.COLOR_3,
                new SensorValues.Sensor<Object>(() -> {
                    colorSensor3.update();
                    return getBallColor(colorSensor3.getRed(), colorSensor3.getGreen(), colorSensor3.getBlue());
                }, 0));

        setBlockerMode(BlockerMode.UP);
        setTransferMode(TransferMode.UP);

    }


    @Override
    public void read() {
        robot.sensorValues.update(Sensors.SensorType.CAROUSEL);
        double currentPosition = robot.getSensorValue(Sensors.SensorType.CAROUSEL);
        telemetry.addData("Carousel Current Position: ", currentPosition);
        boolean proximity = robot.getSensorValue(Sensors.SensorType.INTAKE_PROXIMITY);
        telemetry.addData("Proximity:", proximity);
        telemetry.addData("Carousel Section: ", "%s, %s, %s", carouselSection1, carouselSection2, carouselSection3);
        carouselActuator.setCurrentPosition(currentPosition);
    }

    @Override
    public void periodic() {
        if (carouselMode == CarouselMode.STOP) {
            carouselActuator.periodic(0);
        } else if (carouselMode == CarouselMode.TRANSFER) {
            carouselActuator.periodic(0.8);
        } else if (carouselMode == CarouselMode.TRANSFER_SLOW) {
            carouselActuator.periodic(0.2);
        } else if (carouselMode == CarouselMode.PID) {
            carouselActuator.periodic();
        }
    }

    @Override
    public void write () {
        carouselActuator.write();
        intakeActuator.write();
        transferActuator.write();
        blockerActuator.write();
    }

    public void scanCarousel () {
        robot.getSensorValue(Sensors.SensorType.COLOR_1);
        robot.getSensorValue(Sensors.SensorType.COLOR_2);
        robot.getSensorValue(Sensors.SensorType.COLOR_3);

        Globals.BallColor ball1, ball2, ball3;
        ball1 = robot.getSensorValue(Sensors.SensorType.COLOR_1);
        ball2 = robot.getSensorValue(Sensors.SensorType.COLOR_2);
        ball3 = robot.getSensorValue(Sensors.SensorType.COLOR_3);

        carouselSection1.setColor(ball1);
        carouselSection2.setColor(ball2);
        carouselSection3.setColor(ball3);
    }

    public void clearCarousel () {
        carouselSection1.setColor(Globals.BallColor.NONE);
        carouselSection2.setColor(Globals.BallColor.NONE);
        carouselSection3.setColor(Globals.BallColor.NONE);

    }

    public void scanProximity () {
        robot.sensorValues.update(Sensors.SensorType.INTAKE_PROXIMITY);
    }

    public void setCarouselMode(CarouselMode mode) { carouselMode = mode; }

    public void setCarouselPID(double angle){
        carouselMode = CarouselMode.PID;
        carouselActuator.setTargetPosition(angle);
    }

    public void setIntakeMode(IntakeMode mode){
        intakeMode = mode;

        switch (mode) {
            case STOP:
                intakeActuator.setTargetPower(0);
                break;
            case INTAKE:
                intakeActuator.setTargetPower(1);
                break;
            case INTAKE_SLOW:
                intakeActuator.setTargetPower(0.5);
                break;
            case OUTTAKE:
                intakeActuator.setTargetPower(-1);
                break;
            case OUTTAKE_SLOW:
                intakeActuator.setTargetPower(-0.5);
                break;

        }
    }

    public void setTransferMode(TransferMode mode){
        transferMode = mode;
        switch (mode) {
            case UP:
                transferActuator.setTargetPosition(0.775);
                break;
            case DOWN:
                transferActuator.setTargetPosition(0.31);
        }
    }

    public void setBlockerMode(BlockerMode mode) {
        blockerMode = mode;
        switch (mode) {
            case UP:
                blockerActuator.setTargetPosition(0.415);
                break;
            case DOWN:
                blockerActuator.setTargetPosition(0.55);
        }
    }

    private Globals.BallColor getBallColor(double r, double g, double b) {
        if (b > g && b > 40 && b > (r*2)) {
            return Globals.BallColor.PURPLE;
        } else if(g > 1.75 * r && g > 55 && b> 45){
            return Globals.BallColor.GREEN;
        } else{
            return Globals.BallColor.NONE;
        }
    }

    public class CarouselSection{
        private final double transferPosition;
        private Globals.BallColor color = Globals.BallColor.NONE;

        public CarouselSection(double transferPosition){
            this.transferPosition = transferPosition;
        }

        public Globals.BallColor getColor() {return color;}
        public void setColor(Globals.BallColor color){
            this.color = color;
        }

        public double getTransferPosition() {
        return transferPosition;
        }
    }
}


