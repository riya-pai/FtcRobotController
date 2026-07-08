package org.firstinspires.ftc.teamcode.pathing.util;

import static org.firstinspires.ftc.teamcode.pathing.util.QuinticArcLengthUtil.arcLength;

public class QuinticSpline {
    private final QuinticPolynomial xFunc, yFunc;

    public QuinticSpline(QuinticPolynomial xFunc, QuinticPolynomial yFunc) {
        this.xFunc = xFunc;
        this.yFunc = yFunc;
    }

    public Point getPointAt(double t) {
        return new Point(xFunc.valueAt(t), yFunc.valueAt(t));
    }

    public Vector2D getFirstDerivativeAt(double t) {
        return new Vector2D(xFunc.firstDerivativeAt(t), yFunc.firstDerivativeAt(t));
    }

    public Vector2D getSecondDerivativeAt(double t) {
        return new Vector2D(xFunc.secondDerivativeAt(t), yFunc.secondDerivativeAt(t));
    }

    public Vector2D getThirdDerivativeAt(double t) {
        return new Vector2D(xFunc.thirdDerivativeAt(t), yFunc.thirdDerivativeAt(t));
    }

    public double getRemainingLengthFrom(double t) {
        return arcLength(t, xFunc.getCoefficients(), yFunc.getCoefficients(), 1e-6);
    }
}
