package org.firstinspires.ftc.teamcode.util.actuator;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

public class MotorActuator {
    private List<DcMotorEx> motorList = new ArrayList<>();
    private CustomPIDController controller;
    private double feedforward = 0.0;
    private double velocityComp = 0.0;

    private double currentPosition = 0.0;
    private double power = 0.0;
    private double previousPower = 0.0;
    private double targetPosition = 0.0;
    private double tolerance = 0.0;
    private double limit = 0.0;

    private boolean reached = false;

    private double voltage = 12;

    private enum MODE {
        ANGLE,
        LINEAR
    }

    private MODE mode = MODE.LINEAR;

    private Supplier<Object> topic;

    public MotorActuator(DcMotorEx ... motors) {
        for (DcMotorEx m : motors) {
            this.motorList.add(m);
        }
        read();
    }

    public MotorActuator(Supplier<Object> topic, DcMotorEx... motors) {
        for (DcMotorEx m : motors) {
            this.motorList.add(m);
        }
        this.topic = topic;
        read();
    }

    public void read() {
        if (topic != null) {
            Object value = topic.get();
            if (value instanceof Integer) {
                this.currentPosition = (int) value;
                return;
            } else if (value instanceof Double) {
                this.currentPosition = (double) value;
                return;
            }
        }
        this.currentPosition = 0.0;
    }

    public void periodic(double manualPower) { //TELEOP
        this.power = manualPower;
    }

    public void periodic() {
        if (controller != null) {
            double error = targetPosition - currentPosition;
            controller.updateError(error);
            this.power = controller.runPIDF();
            this.power += (feedforward * Math.signum(error));
            this.power = MathUtils.clamp(power, -1, 1);
            if (Math.abs(error) < 1) power = 0;
        }

        this.power = Range.clip(power * (12 / voltage), -1, 1);;
        this.reached = Math.abs(targetPosition - currentPosition) < tolerance;
    }

    public void write() {
        if (Math.abs(power - previousPower) > 0.005) {
            for (DcMotorEx m : motorList) {
                m.setPower(power);
                previousPower = power;
            }
        }
    }

    public MotorActuator setPIDController(CustomPIDController controller) {
        this.controller = controller;
        return this;
    }

    public MotorActuator setFeedfoward(double feedfoward) {
        this.feedforward = feedfoward;
        return this;
    }

    public MotorActuator setVelocityCompenation(double ff) {
        this.velocityComp = ff;
        return this;
    }

    public MotorActuator setCurrentPosition(double position) {
        this.currentPosition = position;
        return this;
    }

    public MotorActuator setErrorTolerance(int tolerance) {
        this.tolerance = tolerance;
        return this;
    }

    public MotorActuator setLimit(int limit) {
        this.limit = limit;
        return this;
    }

    public MotorActuator setMode(MODE mode) {
        this.mode = mode;
        return this;
    }

    public void setTargetPosition(double targetPosition) {
//        this.targetPosition = Math.min(targetPosition, limit);
        this.targetPosition = targetPosition;
    }

    public void updatePIDCoefficients(CustomPIDTriplet triplet) {
        this.controller.setCoefficients(triplet);
    }

    public void setBatteryVoltage(double voltage) {
        this.voltage = voltage;
    }

    public void setTargetPower(double power) {
        this.power = power;
    }

    public boolean hasReached() {return this.reached;}

    public double getPosition() {
        return currentPosition;
    }

    public double getPower() {
        return this.previousPower;
    }

    public double getTargetPosition() {
        return this.targetPosition;
    }
}

