package org.firstinspires.ftc.teamcode.util.actuator;

import org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff.WServo;

import java.util.ArrayList;
import java.util.List;

public class ServoActuator {
    private List<WServo> servoList = new ArrayList<>();
    private double prevTargetPosition = -1;
    private double targetPosition = -1;
    private double offset = 0;

    public ServoActuator(WServo... servos) {
        for (WServo s : servos) {
            this.servoList.add(s);
        }
    }

    public void write() {
        if (Math.abs(targetPosition - prevTargetPosition) > 0.001) {
            for (WServo s : servoList) {
                s.setPosition(targetPosition + offset);
                prevTargetPosition = targetPosition;
            }
        }
    }

    public void setTargetPosition(double targetPosition) {
        this.targetPosition = targetPosition;
    }

    public ServoActuator setOffset(double offset) {
        this.offset = offset;
        return this;
    }
    public double getTargetPosition() {
        return targetPosition;
    }
}

