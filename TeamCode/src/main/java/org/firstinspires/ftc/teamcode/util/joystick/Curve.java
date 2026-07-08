package org.firstinspires.ftc.teamcode.util.joystick;
import com.qualcomm.robotcore.util.Range;

public class Curve {
    private static final double minimum = 0.05;

    public static double tangent(double input) { //alphatronic
        if (Math.abs(input) < minimum) return 0;
        input = Range.clip(input, -1.0, 1.0);
        return Math.signum(input) * (0.5 * Math.tan(1.12 * Math.abs(input)));
    }

    public static double sine(double input) { //teddy
        if (Math.abs(input) < minimum) return 0;
        input = Range.clip(input, -1.0, 1.0);
        return Math.signum(input) * Math.sin((Math.PI/2) * Math.pow(Math.abs(input), 3));
    }

    public static double polynomial(double input, int degree) { //simple input^n
        if (Math.abs(input) < minimum) return 0;
        input = Range.clip(input, -1.0, 1.0);
        return Math.signum(input) * Math.pow(Math.abs(input), degree);
    }

    public static double random(double input) { // from vex
        if (Math.abs(input) < minimum) return 0;
        input = Range.clip(input, -1.0, 1.0);
        return Math.signum(input) * (0.831 * Math.pow(Math.abs(input), 3) + 0.169 * Math.abs(input));
    }
}
