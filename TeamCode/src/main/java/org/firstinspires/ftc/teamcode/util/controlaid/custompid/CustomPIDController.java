package org.firstinspires.ftc.teamcode.util.controlaid.custompid;

import com.qualcomm.robotcore.util.Range;

public class CustomPIDController {
    private CustomPIDTriplet coefficients;
    private double previousError;
    private double error;
    private double position;
    private double targetPosition;
    private double errorIntegral;
    private double errorDerivative;
    private long previousUpdateTimeNano;
    private long deltaTimeNano;
    private double limit = 1;

    public CustomPIDController(CustomPIDTriplet set) {
        this.setCoefficients(set);
        this.reset();
    }

    public CustomPIDController setIntegralLimit(double limit) {
        this.limit = limit;
        return this;
    }

    public double runPIDF() {
        return this.error * this.P() + this.errorDerivative * this.D() + Range.clip(this.errorIntegral * this.I(), -limit, limit);
    }

    public void updateError(double error) {
        this.previousError = this.error;
        this.error = error;
        this.deltaTimeNano = System.nanoTime() - this.previousUpdateTimeNano;
        this.previousUpdateTimeNano = System.nanoTime();
        this.errorIntegral += error * ((double)this.deltaTimeNano / 1e9);
        this.errorDerivative = (error - this.previousError) / ((double)this.deltaTimeNano / 1e9);
    }

    public void reset() {
        this.previousError = 0.0;
        this.error = 0.0;
        this.position = 0.0;
        this.targetPosition = 0.0;
        this.errorIntegral = 0.0;
        this.errorDerivative = 0.0;
        this.previousUpdateTimeNano = System.nanoTime();
    }

    public void setTargetPosition(double set) {
        this.targetPosition = set;
    }

    public double getTargetPosition() {
        return this.targetPosition;
    }

    public void setCoefficients(CustomPIDTriplet set) {
        this.coefficients = set;
    }

    public CustomPIDTriplet getCoefficients() {
        return this.coefficients;
    }

    public void setP(double set) {
        this.coefficients.P = set;
    }

    public double P() {
        return this.coefficients.P;
    }

    public void setI(double set) {
        this.coefficients.I = set;
    }

    public double I() {
        return this.coefficients.I;
    }

    public void setD(double set) {
        this.coefficients.D = set;
    }

    public double D() {
        return this.coefficients.D;
    }

    public double getError() {
        return this.error;
    }
}
