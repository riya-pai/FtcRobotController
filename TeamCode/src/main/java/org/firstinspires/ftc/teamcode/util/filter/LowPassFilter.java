package org.firstinspires.ftc.teamcode.util.filter;

public class LowPassFilter {
    private final double coeff;
    private double past;

    public LowPassFilter(double coefficient) {
        this.coeff = coefficient;
    }

    public double calculate(double current) {
        double value = coeff * current + (1 - coeff) * past;
        past = value; //past = current
        return value;
    }
}
