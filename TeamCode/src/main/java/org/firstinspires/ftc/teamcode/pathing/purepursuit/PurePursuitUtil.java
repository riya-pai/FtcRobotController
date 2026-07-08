package org.firstinspires.ftc.teamcode.pathing.purepursuit;//package org.firstinspires.ftc.teamcode.purepursuit;

import org.firstinspires.ftc.teamcode.pathing.util.Point;

public class PurePursuitUtil {
    public static Point lineCircleIntersection(Point pointA, Point pointB, Point center, double radius) {
        double baX = pointB.getX() - pointA.getX();
        double baY = pointB.getY() - pointA.getY();
        double caX = center.getX() - pointA.getX();
        double caY = center.getY() - pointA.getY();
        double a = baX * baX + baY * baY;
        double bBy2 = baX * caX + baY * caY;
        double c = caX * caX + caY * caY - radius * radius;
        double pBy2 = bBy2 / a;
        double q = c / a;
        double disc = pBy2 * pBy2 - q;
        if (disc < 0) {
            return pointA;
        }

        double tmpSqrt = Math.sqrt(disc);
        double abScalingFactor1 = -pBy2 + tmpSqrt;
        double abScalingFactor2 = -pBy2 - tmpSqrt;
        Point p1 = new Point(pointA.getX() - baX * abScalingFactor1, pointA.getY() - baY * abScalingFactor1);
        if (disc == 0) {
            return p1;
        }
        Point p2 = new Point(pointA.getX() - baX * abScalingFactor2, pointA.getY() - baY * abScalingFactor2);
        return Math.hypot(pointB.getX() - p1.getX(), pointB.getY() - p1.getY()) > Math.hypot(pointB.getX() - p2.getX(), pointB.getY() - p2.getY()) ? p2 : p1;
    }

    public static Point closestPointOnSegment(Point P, Point A, Point B) {
        double vx = B.getX() - A.getX();
        double vy = B.getY() - A.getY();
        double wx = P.getX() - A.getX();
        double wy = P.getY() - A.getY();

        double ab2 = vx*vx + vy*vy;
        if (ab2 <= 1e-12) { // degenerate segment
            return new Point(A.getX(), A.getY());
        }

        double t = (wx*vx + wy*vy) / ab2; // projection parameter
        if (t <= 0.0) return new Point(A.getX(), A.getY());
        if (t >= 1.0) return new Point(B.getX(), B.getY());
        return new Point(A.getX() + t*vx, A.getY() + t*vy);
    }
}
