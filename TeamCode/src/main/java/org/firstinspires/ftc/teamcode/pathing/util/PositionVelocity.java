package org.firstinspires.ftc.teamcode.pathing.util;

public class PositionVelocity {
    private final Pose position;
    private final Pose velocity;

    public PositionVelocity(Pose position, Pose velocity) {
        this.position = position;
        this.velocity = velocity;
    }

    public Pose getPosition() {
        return position;
    }

    public Pose getVelocity() {
        return velocity;
    }
}
