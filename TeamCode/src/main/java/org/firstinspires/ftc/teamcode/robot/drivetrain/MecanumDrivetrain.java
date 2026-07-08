package org.firstinspires.ftc.teamcode.robot.drivetrain;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.util.system.SubsystemCore;

public class MecanumDrivetrain extends SubsystemCore implements Drivetrain{
    private final RobotHardware robot;

    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;

    double[] previousPowers = new double[4];
    double[] currentPowers = new double[4];

    public MecanumDrivetrain(HardwareMap hardwareMap, boolean brakeDrivetrain) {
        robot = RobotHardware.getInstance();

        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        if (brakeDrivetrain) {
            frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        else {
            frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    @Override
    public void set(double x, double y, double h) {
        currentPowers[0] = y + x + h;
        currentPowers[1] = y - x + h;
        currentPowers[2] = y - x - h;
        currentPowers[3] = y + x - h;

        double max = 0;
        for(double d : currentPowers){
            if(Math.abs(d) > max){
                max = Math.abs(d);
            }
        }

        if (max > 1) {
            for (int i = 0; i < currentPowers.length; i++) {
                double current = currentPowers[i];
                currentPowers[i] = current / max;
            }
        }
    }

    @Override
    public void set(double[] powers) {
        //frontLeft, backLeft, frontRight, backRight
        currentPowers[0] = powers[0];
        currentPowers[1] = powers[1];
        currentPowers[2] = powers[2];
        currentPowers[3] = powers[3];
    }

    @Override
    public void read() {}

    @Override
    public void periodic() {}

    @Override
    public void write() {
        if (Math.abs(currentPowers[0] - previousPowers[0]) > 0.005) {
            frontLeft.setPower(currentPowers[0]);
            previousPowers[0] = currentPowers[0];
        }
        if (Math.abs(currentPowers[1] - previousPowers[1]) > 0.005) {
            backLeft.setPower(currentPowers[1]);
            previousPowers[1] = currentPowers[1];
        }
        if (Math.abs(currentPowers[2] - previousPowers[2]) > 0.005) {
            frontRight.setPower(currentPowers[2]);
            previousPowers[2] = currentPowers[2];
        }
        if (Math.abs(currentPowers[3] - previousPowers[3]) > 0.005) {
            backRight.setPower(currentPowers[3]);
            previousPowers[3] = currentPowers[3];
        }
    }

    @Override
    public void reset() {
        stop();
    }

    public void stop() {
        set(0, 0, 0);
    }

    public void forceBrakeMode() {
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void forceFloatMode() {
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public DcMotorEx getFrontLeft() {
        return this.frontLeft;
    }

    public DcMotorEx getFrontRight() {
        return this.frontRight;
    }

    public DcMotorEx getBackLeft() {
        return this.backLeft;
    }

    public DcMotorEx getBackRight() {
        return this.backRight;
    }
}

