package org.firstinspires.ftc.teamcode.util.debug;
import com.acmerobotics.dashboard.canvas.Canvas;

import org.firstinspires.ftc.teamcode.pathing.gvf.bezier.curve.Curve;
import org.firstinspires.ftc.teamcode.pathing.util.Point;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;
import org.firstinspires.ftc.teamcode.pathing.util.Vector2D;

import java.util.ArrayList;
import java.util.List;

public class Drawing {
    public static void clear(Canvas canvas) {
        canvas.clear();
    }

    public static void drawRobot(Canvas canvas, Pose pose, String color) {
        canvas.setStroke(color).strokeCircle(pose.getX(), pose.getY(), 7);
        Vector2D v = pose.headingVector().mult(9);
        double x1 = pose.getX() + v.getX() / 2, y1 = pose.getY() + v.getY() / 2;
        double x2 = pose.getX() + v.getX(), y2 = pose.getY() + v.getY();
        canvas.strokeLine(x1, y1, x2, y2);
    }


    public static void drawLine(Canvas canvas, Pose pose, Vector2D vector, String color, double scalar) {
        canvas.setStroke(color);
        Vector2D v = vector.unit().mult(scalar);
        double x1 = pose.getX() + v.getX() / 2, y1 = pose.getY() + v.getY() / 2;
        double x2 = pose.getX() + v.getX(), y2 = pose.getY() + v.getY();
        canvas.strokeLine(x1, y1, x2, y2);
    }

    public static void drawCurve(Canvas canvas, Curve curve, String color) {
        double[] x = new double[100];
        double[] y = new double[100];
        canvas.setStroke(color);
        for (int i = 0; i < 100; i++) {
            double temp = (double) i / 100;
            Point p = curve.getPoint(temp);
            x[i] = p.getX();
            y[i] = p.getY();
        }
        canvas.strokePolyline(x, y);
    }

    public static void drawPurePursuit(Canvas canvas, ArrayList<Point> points, String color) {
        double[] x = new double[points.size()];
        double[] y = new double[points.size()];
        canvas.setStroke(color);
        for (int i = 0; i < points.size(); i++) {
            x[i] = points.get(i).getX();
            y[i] = points.get(i).getY();
        }
        canvas.strokePolyline(x, y);
    }

    public static void drawPoseHistory(Canvas canvas, List<Pose> poseHistory, String color) {
        canvas.setStroke(color);
        double[] xPoints = new double[poseHistory.size()];
        double[] yPoints = new double[poseHistory.size()];
        for (int i = 0; i < poseHistory.size(); i++) {
            Pose pose = poseHistory.get(i);
            xPoints[i] = pose.getX();
            yPoints[i] = pose.getY();
        }
        canvas.strokePolyline(xPoints, yPoints);
    }
}

