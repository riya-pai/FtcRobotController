package org.firstinspires.ftc.teamcode.util.actuator;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.MathUtils;

import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDController;
import org.firstinspires.ftc.teamcode.util.controlaid.custompid.CustomPIDTriplet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;

public class CRServoActuator {
    private List<CRServo> servoList = new ArrayList<>();
    private CustomPIDController controller;
    private double feedforward = 0.0;


    private double currentPosition = 0.0;
    private double power = 0.0;
    private double previousPower = 0.0;
    private double targetPosition = 0.0;
    private double tolerance = 10;
//    private double limit = 0.0;

    private boolean reached = false;

    private Supplier<Object> topic;

    public CRServoActuator(CRServo ... servos) {
        Collections.addAll(servoList, servos);
    }

    public CRServoActuator(Supplier<Object> topic, CRServo... servos) {
        for (CRServo c : servos) {
            this.servoList.add(c);
        }
        this.topic = topic;
        read();
    }

    public void read() {
        if (topic != null) {
            Object value = topic.get();
            if (value instanceof Double) {
                this.currentPosition = (double) value;
                return;
            }
        }
        this.currentPosition = 0.0;
    }

    public void periodic(double manualPower) {
        this.power = manualPower;
    }

    public void periodic() {
        double wrappedCurrentPosition = currentPosition > 180 ? currentPosition -= 360 : currentPosition;
        while(targetPosition - wrappedCurrentPosition > 180) targetPosition -= 360;
        while(targetPosition - wrappedCurrentPosition < -180) targetPosition += 360;
        if (controller != null) {
            controller.updateError(targetPosition - currentPosition);
            this.power = controller.runPIDF();
            this.power += feedforward * Math.signum(targetPosition - currentPosition);
            this.power = MathUtils.clamp(power, -1, 1);
        }

        this.reached = Math.abs(targetPosition - currentPosition) < tolerance;
    }

    public void write() {
        if (Math.abs(power - previousPower) > 0.005) {
            for (CRServo c : servoList) {
                c.setPower(power);
                previousPower = power;
            }
        }
    }

    public CRServoActuator setPIDController(CustomPIDController controller) {
        this.controller = controller;
        return this;
    }

    public void updatePIDCoefficients(double p, double i, double d) {
        if (this.controller != null) {this.controller.setCoefficients(new CustomPIDTriplet(p, i, d));}
    }

    public CRServoActuator setFeedfoward(double feedfoward) {
        this.feedforward = feedfoward;
        return this;
    }

    public void setCurrentPosition(double position) {
        this.currentPosition = position;
    }

    public CRServoActuator setErrorTolerance(int tolerance) {
        this.tolerance = tolerance;
        return this;
    }

//    public CRServoActuator setLimit(int limit) {
//        this.limit = limit;
//        return this;
//    }

    public void setTargetPosition(double targetPosition) {
        this.targetPosition = targetPosition;
    }

    public void updatePIDCoefficients(CustomPIDTriplet triplet) {
        this.controller.setCoefficients(triplet);
    }

    public void setTargetPower(double power) {
        this.power = Range.clip(power, -1, 1);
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

