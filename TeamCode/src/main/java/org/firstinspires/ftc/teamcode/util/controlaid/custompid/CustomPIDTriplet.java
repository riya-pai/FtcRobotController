package org.firstinspires.ftc.teamcode.util.controlaid.custompid;

import androidx.annotation.NonNull;

public class CustomPIDTriplet {
    public double P;
    public double I;
    public double D;

    public CustomPIDTriplet(double p, double i, double d) {
        this.P = p;
        this.I = i;
        this.D = d;
    }

    public void setCoefficients(double p, double i, double d, double f) {
        this.P = p;
        this.I = i;
        this.D = d;
    }

    @NonNull
    public String toString() {
        return "P: " + this.P + ", I: " + this.I + ", D: " + this.D;
    }
}

