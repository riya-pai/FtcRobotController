package org.firstinspires.ftc.teamcode.pathing.util;

import static org.firstinspires.ftc.teamcode.util.Util.epsilonEquals;

public class Point {
    public double x, y;

    public Point(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public Point() {
        this.x = 0;
        this.y = 0;
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public Point add(Point other) {
        return new Point(x + other.x, y + other.y);
    }

    public double distanceTo(Point point) {
        return Math.sqrt(this.distanceSquared(point));
    }

    public double distanceSquared(Point point) {
        return (point.x - x) * (point.x - x) + (point.y - y) * (point.y - y);
    }

    public double atan(){
        return Math.atan2(x, y);
    }

    public double trueAngle(){
        return Math.atan2(y, x);
    }

    public Point subt(Point other) {
        return new Point(
                x - other.x,
                y - other.y
        );
    }

    public Vector2D toVector2D() {
        return new Vector2D(x, y);
    }

    public boolean equals(Point other) {
        return (epsilonEquals(this.x, other.x) && epsilonEquals(this.y, other.y));//this.x == other.x && this.y == other.y);
    }
}
