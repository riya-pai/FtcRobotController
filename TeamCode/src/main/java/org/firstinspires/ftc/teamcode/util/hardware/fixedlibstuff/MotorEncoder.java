package org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff;
import com.qualcomm.robotcore.hardware.HardwareDevice;

import org.firstinspires.ftc.teamcode.util.hardware.fixedlibstuff.WMotor;

public class MotorEncoder implements HardwareDevice{
    public WMotor.Encoder encoder;

    public MotorEncoder(WMotor.Encoder encoder) {
        this.encoder = encoder;
    }

    @Override
    public Manufacturer getManufacturer() {
        return null;
    }

    @Override
    public String getDeviceName() {
        return "getDeviceName(): unused";
    }

    @Override
    public String getConnectionInfo() {
        return null;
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

    public void setResetVal(int resetVal) {this.encoder.setResetVal(resetVal);}

    public double getPosition() {
        return this.encoder.getPosition();
    }

    public double getRawVelocity() {
        return this.encoder.getRawVelocity();
    }

    public double getCorrectedVelocity() {
        return this.encoder.getCorrectedVelocity();
    }
}

