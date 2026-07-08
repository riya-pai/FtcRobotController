package org.firstinspires.ftc.teamcode.pathing.util;

public class QuinticArcLengthUtil {
    // Evaluate derivative of a quintic position poly a0..a5 at t:
    // a1 + 2*a2*t + 3*a3*t^2 + 4*a4*t^3 + 5*a5*t^4
    public static double evalDerivative(double[] a, double t) {
        // Horner-style for efficiency: compute from highest power downward
        // but derivative coefficients are different; here's a straightforward form:
        return a[1] + 2.0*a[2]*t + 3.0*a[3]*t*t + 4.0*a[4]*t*t*t + 5.0*a[5]*t*t*t*t;
    }

    public static double integrand(double t, double[] ax, double[] ay) {
        double dx = evalDerivative(ax, t);
        double dy = evalDerivative(ay, t);
        return Math.hypot(dx, dy); // sqrt(dx*dx + dy*dy)
    }

    // Adaptive Simpson helper
    private static double adaptiveSimpsonRec(double a, double b, double eps, double S,
                                             double fa, double fm, double fb,
                                             double[] ax, double[] ay, int depth) {
        double m = 0.5*(a + b);
        double lm = 0.5*(a + m);
        double rm = 0.5*(m + b);
        double flm = integrand(lm, ax, ay);
        double frm = integrand(rm, ax, ay);
        double left  = (fa + 4*flm + fm) * (m - a) / 6.0;
        double right = (fm + 4*frm + fb) * (b - m) / 6.0;
        double S2 = left + right;
        if (depth <= 0 || Math.abs(S2 - S) <= 15*eps) {
            return S2 + (S2 - S)/15.0;
        }
        return adaptiveSimpsonRec(a, m, eps/2, left, fa, flm, fm, ax, ay, depth-1)
                + adaptiveSimpsonRec(m, b, eps/2, right, fm, frm, fb, ax, ay, depth-1);
    }

    // Public API: ax and ay are length-6 arrays a0..a5 for x and y polynomials
    public static double arcLength(double t0, double[] ax, double[] ay, double eps) {
        double t1 = 1;
        double fa = integrand(t0, ax, ay);
        double fb = integrand(t1, ax, ay);
        double fm = integrand((t0 + t1)/2.0, ax, ay);
        double S = (fa + 4*fm + fb) * (t1 - t0) / 6.0;
        return adaptiveSimpsonRec(t0, t1, eps, S, fa, fm, fb, ax, ay, 20);
    }
}
