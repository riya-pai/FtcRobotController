package org.firstinspires.ftc.teamcode.util.actuator;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.util.filter.LowPassFilter;
import org.firstinspires.ftc.teamcode.util.filter.MovingAverageFilter;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class FlywheelActuator {
    //    private final double flywheelRadius;
//    private final double flywheelWeight;
//    private final double elementWeight;
//    private final double momentInertia;
//    private double targetElementVelocity;
    private double targetVelocity;

    private final List<DcMotorEx> motorList = new ArrayList<>();
    private VelocityPIDFController controller = null;
    private VelocityPIDFController secondaryController = null;
    private WInterpLUT feedforwardLUT = null;

    private double currentVelocity = 0;
    private double ticksPerSecond = 0;
    private double power = 0;
    private double maxVelocity = 400;
    private double minVelocity = -400;

    private double previousPower = 0.0;
    private double tolerance = 10;

    private boolean reached = false;

    private LowPassFilter lowPassFilter = null;
    private MovingAverageFilter movingAverageFilter = null;

    private double voltage = 12;

    private int ticksPerRotation = 28;
    private double gearRatio = 1;

    private double pidSwitch = 50;

    public FlywheelActuator(int ticksPerRotation, double gearRatio, DcMotorEx... motors) {
//        this.flywheelRadius = flywheelRadius;
//        this.flywheelWeight = flywheelWeight;
//        this.elementWeight = elementWeight;
//        this.momentInertia = 0.5 * this.flywheelWeight * Math.pow(flywheelRadius,2);
        this.ticksPerRotation = ticksPerRotation;
        this.gearRatio = gearRatio;
        this.motorList.addAll(Arrays.asList(motors));
    }

    public void periodic(double power) {
        //filter
        if (lowPassFilter != null) {
            currentVelocity = lowPassFilter.calculate(currentVelocity);
        }
        if (movingAverageFilter != null) {
            currentVelocity = movingAverageFilter.calculate(currentVelocity);
        }

        this.power = Range.clip(power * (12 / voltage), -1, 1);
        ;
    }
}