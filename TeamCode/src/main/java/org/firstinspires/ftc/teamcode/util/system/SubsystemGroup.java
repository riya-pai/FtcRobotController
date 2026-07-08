package org.firstinspires.ftc.teamcode.util.system;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class SubsystemGroup {
    private List<SubsystemCore> group = new ArrayList<>();

    public SubsystemGroup(SubsystemCore ... subsystems) {
        Collections.addAll(group, subsystems);
    }

    public void read() {
        for (SubsystemCore subsystem : group) {
            subsystem.read();
        }
    }

    public void periodic() {
        for (SubsystemCore subsystem : group) {
            subsystem.periodic();
        }
    }

    public void write() {
        for (SubsystemCore subsystem : group) {
            subsystem.write();
        }
    }

    public void reset() {
        for (SubsystemCore subsystem : group) {
            subsystem.reset();
        }
    }
}
