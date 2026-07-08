package org.firstinspires.ftc.teamcode.util.controlaid.gainpid;

public class PIDTriplet {
    private double P, I, D;

    public PIDTriplet(double P, double I, double D) {
        this.P = P;
        this.I = I;
        this.D = D;
    }

    public double getP() {
        return this.P;
    }

    public double getI() {
        return this.I;
    }

    public double getD() {
        return this.D;
    }
}
