package org.firstinspires.ftc.teamcode.util.controlaid.filteredpid;

import androidx.annotation.NonNull;

public class FilteredPIDTriplet {
    public double P;
    public double I;
    public double D;
    public double T;

    public FilteredPIDTriplet(double p, double i, double d, double t, double f) {
        this.P = p;
        this.I = i;
        this.D = d;
        this.T = t;
    }

//    public FilteredPIDTriplet(double p, double i, double d, double t) {
//        this.usingEquation = true;
//        this.P = p;
//        this.I = i;
//        this.D = d;
//        this.T = t;
//    }

    public void setCoefficients(double p, double i, double d, double t, double f) {
        this.P = p;
        this.I = i;
        this.D = d;
        this.T = t;
    }

    @NonNull
    public String toString() {
        return "P: " + this.P + ", I: " + this.I + ", D: " + this.D + ", T: " + this.T;
    }
}

