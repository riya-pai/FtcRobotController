package org.firstinspires.ftc.teamcode.util.controlaid.gainpid;

import android.util.Pair;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * A lookup table that interpolates a PIDTriplet (P, I, D) value based on input X.
 * Only P and D are interpolated; I is always returned as 0.
 */
public class PIDInterpLUT {

    private List<Double> mX = new ArrayList<>();
    private List<Double> mYp = new ArrayList<>();
    private List<Double> mYi = new ArrayList<>();
    private List<Double> mYd = new ArrayList<>();
    private List<Double> mMp = new ArrayList<>();
    private List<Double> mMi = new ArrayList<>();
    private List<Double> mMd = new ArrayList<>();

    private PIDInterpLUT() {
    }

    /**
     * Build a PIDTriplet LUT from control points. I-term is ignored (always 0).
     * @param pairs array of (input, PIDTriplet) control points
     */
    @SuppressWarnings("unchecked")
    public static PIDInterpLUT build(Pair<Double, PIDTriplet>... pairs) {
        PIDInterpLUT ret = new PIDInterpLUT();
        // extract X, P, D
        for (Pair<Double, PIDTriplet> p : pairs) {
            ret.mX.add(p.first);
            ret.mYp.add(p.second.getP());
            ret.mYi.add(p.second.getI());
            ret.mYd.add(p.second.getD());
        }
        ret.createLUT(ret.mX, ret.mYp, ret.mMp);
        ret.createLUT(ret.mX, ret.mYi, ret.mMi);
        ret.createLUT(ret.mX, ret.mYd, ret.mMd);
        return ret;
    }

    /**
     * Internal method to compute monotone cubic spline tangents (M) for given X and Y arrays.
     */
    private void createLUT(List<Double> x, List<Double> y, List<Double> m) {
        final int n = x.size();
        if (x == null || y == null || x.size() != y.size() || x.size() < 2) {
            throw new IllegalArgumentException("There must be at least two control points and equal lengths.");
        }
        Double[] d = new Double[n - 1];
        Double[] tangents = new Double[n];
        // secant slopes
        for (int i = 0; i < n - 1; i++) {
            double h = x.get(i + 1) - x.get(i);
            if (h <= 0) throw new IllegalArgumentException("X values must be strictly increasing.");
            d[i] = (y.get(i + 1) - y.get(i)) / h;
        }
        // initial tangents
        tangents[0] = d[0];
        for (int i = 1; i < n - 1; i++) tangents[i] = (d[i - 1] + d[i]) * 0.5;
        tangents[n - 1] = d[n - 2];
        // adjust for monotonicity
        for (int i = 0; i < n - 1; i++) {
            if (d[i] == 0) {
                tangents[i] = 0.0;
                tangents[i + 1] = 0.0;
            } else {
                double a = tangents[i] / d[i];
                double b = tangents[i + 1] / d[i];
                double hNorm = Math.hypot(a, b);
                if (hNorm > 9.0) {
                    double t = 3.0 / hNorm;
                    tangents[i] = t * a * d[i];
                    tangents[i + 1] = t * b * d[i];
                }
            }
        }
        m.clear();
        m.addAll(Arrays.asList(tangents));
    }

    /**
     * Interpolate and return a PIDTriplet at the given input X.
     * I-term is always 0.
     */
    public PIDTriplet getTriplet(double input) {
        double pVal = interpValue(input, mYp, mMp);
        double iVal = interpValue(input, mYi, mMi);
        double dVal = interpValue(input, mYd, mMd);
        return new PIDTriplet(pVal, iVal, dVal);
    }

    private double interpValue(double input, List<Double> yList, List<Double> mList) {
        final int n = mX.size();
        if (Double.isNaN(input)) return Double.NaN;
        if (input <= mX.get(0)) return yList.get(0);
        if (input >= mX.get(n - 1)) return yList.get(n - 1);
        int i = 0;
        while (input >= mX.get(i + 1)) {
            i++;
            if (input == mX.get(i)) return yList.get(i);
        }
        double h = mX.get(i + 1) - mX.get(i);
        double t = (input - mX.get(i)) / h;
        double y0 = yList.get(i);
        double y1 = yList.get(i + 1);
        double m0 = mList.get(i);
        double m1 = mList.get(i + 1);
        return (y0 * (1 + 2 * t) + h * m0 * t) * (1 - t) * (1 - t)
                + (y1 * (3 - 2 * t) + h * m1 * (t - 1)) * t * t;
    }

    @Override
    public String toString() {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < mX.size(); i++) {
            if (i > 0) sb.append(", ");
            sb.append("(").append(mX.get(i))
                    .append(", P=").append(mYp.get(i))
                    .append(", I=").append(mYi.get(i))
                    .append(", D=").append(mYd.get(i))
                    .append(")");
        }
        sb.append("]");
        return sb.toString();
    }
}
