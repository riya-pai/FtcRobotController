package org.firstinspires.ftc.teamcode.pathing.util;

import java.util.Locale;

public class Pose extends Point {
    private double x, y, h;

    public Pose(double x, double y, double h) {
        super(x, y);
        this.x = x;
        this.y = y;
        this.h = h;
    }

    public Pose(Point p, double h) {
        super(p.getX(), p.getY());
        this.x = p.getX();
        this.y = p.getY();
        this.h = h;
    }

    public Pose(Vector2D v, double h) {
        super(v.getX(), v.getY());
        this.x = v.getX();
        this.y = v.getY();
        this.h = h;
    }

    public Pose() {
        super();
        this.x = 0;
        this.y = 0;
        this.h = 0;
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public double getH() {
        return this.h;
    }

    public Vector2D toVec2D() {
        return new Vector2D(x, y);
    }

    public Pose subt(Pose other) {
        return new Pose(x - other.x, y - other.y, h - other.h);
    }

    public Pose divide(double scalar) {
        return new Pose(x / scalar, y / scalar, h / scalar);
    }

    public Pose mult(double scalar) {return new Pose(x * scalar, y * scalar, h * scalar);}

    public Vector2D headingVector() {
        return new Vector2D(Math.cos(this.h), Math.sin(this.h)).perp();
    }

    public Pose add(Pose other) {return new Pose(x + other.x, y + other.y, h + other.h);}

    public Pose norm() {
        double max = Math.max(Math.max(Math.abs(this.x), Math.abs(this.y)), Math.abs(this.h));
        if (max > 1) {
            return this.divide(max);
        } else {
            return this;
        }
    }

    public void setHeading(double h) {
        this.h = h;
    }

    @Override
    public String toString() {
        return String.format(Locale.ENGLISH, "%.3f, %.3f, %.3f, %.3f", this.x, this.y, this.h, Math.toDegrees(this.h));
    }
}
