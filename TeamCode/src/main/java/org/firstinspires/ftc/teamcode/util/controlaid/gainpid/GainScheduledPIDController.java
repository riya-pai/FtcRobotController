package org.firstinspires.ftc.teamcode.util.controlaid.gainpid;

import com.seattlesolvers.solverslib.controller.PIDFController;

public class GainScheduledPIDController extends PIDFController {
    public enum GainType {
        HORIZONTAL,
        VERTICAL,
        NONE
    }
    private PIDTriplet normal;

    private PIDInterpLUT horizontalLUT;
    private PIDInterpLUT verticalLUT;

    public GainScheduledPIDController() {
        super(0, 0, 0, 0);
    }

    public GainScheduledPIDController(PIDTriplet norm) {
        super(norm.getP(), norm.getI(), norm.getD(), 0);
        this.normal = norm;
    }

    public GainScheduledPIDController setHorizontalLUT(PIDInterpLUT pid) {
        this.horizontalLUT = pid;
        return this;
    }

    public GainScheduledPIDController setVerticalLUT(PIDInterpLUT pid) {
        this.verticalLUT = pid;
        return this;
    }

    public void updateGainScheduling(double input, GainType type) {
        if (type == GainType.HORIZONTAL) {
            PIDTriplet newTriplet = horizontalLUT.getTriplet(input);
            setPIDF(newTriplet.getP(), newTriplet.getI(), newTriplet.getD(), 0);
        } else if (type == GainType.VERTICAL) {
            PIDTriplet newTriplet = verticalLUT.getTriplet(input);
            setPIDF(newTriplet.getP(), newTriplet.getI(), newTriplet.getD(), 0);
        } else if (type == GainType.NONE){
            setPIDF(normal.getP(), normal.getI(), normal.getD(), 0);
        }else {
            setPIDF(normal.getP(), normal.getI(), normal.getD(), 0);
        }
    }

    public void resetController() {
        setPIDF(normal.getP(), normal.getI(), normal.getD(), 0);
        reset();
    }
}

