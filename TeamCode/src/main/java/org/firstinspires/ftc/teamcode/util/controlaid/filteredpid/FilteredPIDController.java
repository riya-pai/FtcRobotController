package org.firstinspires.ftc.teamcode.util.controlaid.filteredpid;

public class FilteredPIDController {
    private FilteredPIDTriplet coefficients;
    private double previousError;
    private double error;
    private double position;
    private double targetPosition;
    private double errorIntegral;
    private double errorDerivative;
    private double previousDerivative;
    private double filteredDerivative;
    private double feedForwardInput;
    private long previousUpdateTimeNano;
    private long deltaTimeNano;

    public FilteredPIDController(FilteredPIDTriplet set) {
        this.setCoefficients(set);
        this.reset();
    }

    public double runPIDF() {
        return this.error * this.P() + this.filteredDerivative * this.D() + this.errorIntegral * this.I();
    }

    public void updateError(double error) {
        this.previousError = this.error;
        this.error = error;
        this.deltaTimeNano = System.nanoTime() - this.previousUpdateTimeNano;
        this.previousUpdateTimeNano = System.nanoTime();
        this.errorIntegral += error * ((double)this.deltaTimeNano / 1e9);
        this.previousDerivative = this.errorDerivative;
        this.errorDerivative = (error - this.previousError) / ((double)this.deltaTimeNano / 1e9);
        this.filteredDerivative = this.T() * this.previousDerivative + (1.0 - this.T()) * this.errorDerivative;
    }

    public void updateFeedForwardInput(double input) {
        this.feedForwardInput = input;
    }

    public void reset() {
        this.previousError = 0.0;
        this.error = 0.0;
        this.position = 0.0;
        this.targetPosition = 0.0;
        this.errorIntegral = 0.0;
        this.errorDerivative = 0.0;
        this.previousDerivative = 0.0;
        this.filteredDerivative = 0.0;
        this.previousUpdateTimeNano = System.nanoTime();
    }

    public void setTargetPosition(double set) {
        this.targetPosition = set;
    }

    public double getTargetPosition() {
        return this.targetPosition;
    }

    public void setCoefficients(FilteredPIDTriplet set) {
        this.coefficients = set;
    }

    public FilteredPIDTriplet getCoefficients() {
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

    public void setT(double set) {
        this.coefficients.T = set;
    }

    public double T() {
        return this.coefficients.T;
    }

    public double getError() {
        return this.error;
    }
}