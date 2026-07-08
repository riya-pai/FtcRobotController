package org.firstinspires.ftc.teamcode.pathing.util;

import static org.firstinspires.ftc.teamcode.util.Util.EPSILON;

import java.util.Locale;

public class Vector2D {
    public double x, y;

    public Vector2D(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public static Vector2D fromPolar(double magnitude, double heading) {
        return new Vector2D(
                magnitude * Math.cos(heading),
                magnitude * Math.sin(heading)
        );
    }

    public Vector2D() {
        this.x = 0;
        this.y = 0;
    }

    public Vector2D copy() {
        return new Vector2D(this.x, this.y);
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public double magnitude() {
        return Math.hypot(x, y);
    }

    public double angle() {
        return Math.atan2(y, x);
    }

    public double atan() {
        return Math.atan2(x, y);
    }

    public double cross(Vector2D other) {
        return x * other.y - y * other.x;
    }

    public Vector2D setMagnitude(double magnitude) {
        return Vector2D.fromPolar(magnitude, this.angle());
    }

    public Vector2D mult(double scalar) {
        return new Vector2D(x * scalar, y * scalar);
    }

    public Point getAsPoint() {
        return new Point(x, y);
    }

//    public Vector2D limit(double low, double high) {
//        return new Vector2D(
//                Range.clip(x, low, high),
//                Range.clip(y, low, high)
//        );
//    }

    public Vector2D rotate(double theta) {
        return new Vector2D(
                x * Math.cos(theta) - y * Math.sin(theta),
                x * Math.sin(theta) + y * Math.cos(theta)
        );
    }

    public Vector2D rotateVector(double theta) {
        return Vector2D.fromPolar(this.magnitude(), this.angle() + theta);
    }

    public Vector2D project(Vector2D other) {
        double magnitude = other.magnitude();
        double angle = angle();
        return new Vector2D(magnitude * Math.cos(angle), magnitude * Math.sin(angle));
    }

    public Vector2D unit() {
        double magnitude = magnitude();
        if (magnitude < EPSILON) {   //  TODO:
            return new Vector2D();
        }
        return new Vector2D(
                x / magnitude,
                y / magnitude
        );
    }

    public Vector2D perp() {
        return new Vector2D(-y, x);
    }

    public Vector2D add(Vector2D other) {
        return new Vector2D(x + other.x, y + other.y);
    }

    public Vector2D subt(Vector2D other) {
        return new Vector2D(x - other.x, y - other.y);
    }

    public double dot(Vector2D other) {
        return x * other.x + y * other.y;
    }

    @Override
    public String toString() {
        return String.format(Locale.ENGLISH, "%.3f, %.3f", this.x, this.y);
    }
}
