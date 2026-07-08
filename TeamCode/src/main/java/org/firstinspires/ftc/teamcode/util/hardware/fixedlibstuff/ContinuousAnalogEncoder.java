package org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareDevice;

public class ContinuousAnalogEncoder implements HardwareDevice {
    private static double DEFAULT_RANGE = 3.3;
    private final AnalogInput analogEncoder;
    private double analogRange;
    private boolean inverted = false;
    private double offset;
    private double position;
    private double pastPosition;

    public ContinuousAnalogEncoder(AnalogInput enc, boolean inverted) {
        this.analogEncoder = enc;
        this.inverted = inverted;
        analogRange = DEFAULT_RANGE;
    }

    public ContinuousAnalogEncoder(AnalogInput enc, boolean inverted, double analogRange){
        this.analogEncoder = enc;
        this.analogRange = analogRange;
        this.inverted = inverted;
    }

    public ContinuousAnalogEncoder zero() {
        this.offset = getVoltage() / analogRange * 360;
        this.pastPosition = 0;
        this.position = 0;
        return this;
    }

    public ContinuousAnalogEncoder setDirection(boolean inverted) {
        this.inverted = inverted;
        return this;
    }

    public void updatePosition() {
        double currentPosition = normDeg((!inverted ? getVoltage() / analogRange : 1 - (getVoltage() / analogRange)) * 360 - offset);
        double delta = currentPosition - pastPosition;
        if (delta <= -180) {delta += 360;}
        else if (delta >= 180) {delta -= 360;}
        pastPosition = normDeg(currentPosition);
        position += delta;
    }

    public double getPosition() {
        return position;
    }

    private double getVoltage() {
        return this.analogEncoder.getVoltage();
    }
    @Override
    public Manufacturer getManufacturer() {
        return null;
    }

    @Override
    public String getDeviceName() {
        return "";
    }

    @Override
    public String getConnectionInfo() {
        return "";
    }

    @Override
    public int getVersion() {
        return 0;
    }

    @Override
    public void resetDeviceConfigurationForOpMode() {

    }

    @Override
    public void close() {

    }

    private double normDeg(double angle) { // degrees
        double modifiedAngle = angle % 360;
        modifiedAngle = (modifiedAngle + 360) % 360;
        return modifiedAngle;
    }
}
