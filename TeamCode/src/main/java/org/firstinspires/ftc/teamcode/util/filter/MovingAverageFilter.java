package org.firstinspires.ftc.teamcode.util.filter;

public class MovingAverageFilter {
    private double[] values = new double[5];

    public double calculate(double current) {
        double average = 0.0;
        for (int i = 0; i < values.length - 1; i++) {
            values[i] = values[i + 1];
            average += values[i];
        }
        values[values.length - 1] = current;
        average += current;

        return average / values.length;
    }
}
