package org.firstinspires.ftc.teamcode.pathing.purepursuit;//package org.firstinspires.ftc.teamcode.purepursuit;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pathing.util.Point;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;
import org.firstinspires.ftc.teamcode.pathing.util.Vector2D;

import java.util.ArrayList;
import java.util.Collections;

public class PurePursuitPath {
    private final ArrayList<Point> points = new ArrayList<>();
    private int targetIdx = 1;
    private boolean finished = false;
    private boolean extendedFinished = false;

    private ArrayList<Point> currentPath = new ArrayList<>();

    private final double lookahead;

    public Point intersection = new Point();

    public enum Direction {
        FORWARD,
        BACKWARD
    }

    private final Direction pathDirection;
    private Direction targetDirection;

    private final double endHeading;

    public PurePursuitPath(double lookahead, Direction direction, Point... ws) {
        if (ws.length < 2) throw new IllegalArgumentException();
        Collections.addAll(points, ws);

        this.lookahead = lookahead;
        this.pathDirection = direction;
        this.endHeading = -points.get(points.size() - 1).subt(points.get(points.size() - 2)).atan();
    }

    public PurePursuitTarget update(Pose robot) {
        currentPath = points;
        Point prev = points.get(targetIdx - 1);
        Point target = points.get(targetIdx);

        double distance = robot.distanceTo(target);

        double remainingDistance = distance;
        for (int i = targetIdx + 1; i < points.size(); i++) {
            remainingDistance += points.get(targetIdx).distanceTo(points.get(i));
        }

//        double robotAngle = AngleUnit.normalizeRadians(robot.getH());
//        double forwardAngle = -getEndPoint().subt(robot).atan();
//        double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);
//        targetDirection = isInFront(robotAngle, forwardAngle, backwardAngle) ? Direction.FORWARD : Direction.BACKWARD;
        //Math.abs(AngleUnit.normalizeRadians(robotAngle - forwardAngle)) <
                //Math.abs(AngleUnit.normalizeRadians(robotAngle - backwardAngle));

        if(distance > lookahead){
            intersection = PurePursuitUtil.lineCircleIntersection(
                    prev, target, robot, lookahead);

            double robotAngle = AngleUnit.normalizeRadians(robot.getH());
            double forwardAngle = -intersection.subt(robot).atan();
            double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);

            targetDirection = isInFront(robotAngle, forwardAngle, backwardAngle) ? Direction.FORWARD : Direction.BACKWARD;

            double autoAngle = pathDirection == Direction.FORWARD ? forwardAngle : backwardAngle;

            return new PurePursuitTarget(remainingDistance, autoAngle);
        }else{
            if(targetIdx == points.size() - 1){
                finished = true;
                targetDirection = getTargetDirection(robot, getEndPoint());
                double robotAngle = AngleUnit.normalizeRadians(robot.getH());
                double forwardAngle = -getEndPoint().subt(robot).atan();
                double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);
                targetDirection = isInFront(robotAngle, forwardAngle, backwardAngle) ? Direction.FORWARD : Direction.BACKWARD;
                double autoAngle;
                if (pathDirection == targetDirection) {
                    autoAngle = pathDirection == Direction.FORWARD ? forwardAngle : backwardAngle;
                } else {
                    autoAngle = targetDirection == Direction.FORWARD ? forwardAngle : backwardAngle;
                }
                return new PurePursuitTarget(robot.distanceTo(getEndPoint()), autoAngle);
            }else{
                targetIdx++;
                return update(robot);
            }
        }
    }

    public PurePursuitTarget updateExtendedSegment(Pose robot) {
        ArrayList<Point> endSegment = new ArrayList<>();

        Point perpendicularIntersection  = PurePursuitUtil.closestPointOnSegment(robot, getBeforeEndPoint(), getEndPoint());

        Vector2D perpendicularExtension = robot.subt(perpendicularIntersection).toVector2D();
        Vector2D verticalExtension = Vector2D.fromPolar(lookahead, getEndPoint().subt(getBeforeEndPoint()).toVector2D().angle());

        Point second = getEndPoint().subt(perpendicularExtension.getAsPoint());
        Point third = second.add(verticalExtension.getAsPoint());

        endSegment.add(getEndPoint());
        endSegment.add(second);
        endSegment.add(third);

        currentPath = endSegment;

        for (int i = 1; i < endSegment.size(); i++) {
            Point prev = endSegment.get(i - 1);
            Point target = endSegment.get(i);

            double distance = robot.distanceTo(target);
            if (distance > lookahead) {
                intersection = PurePursuitUtil.lineCircleIntersection(prev, target, robot, lookahead);

                double robotAngle = AngleUnit.normalizeRadians(robot.getH());
                double forwardAngle = -intersection.subt(robot).atan();
                double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);

                targetDirection = isInFront(robotAngle, forwardAngle, backwardAngle) ? Direction.FORWARD : Direction.BACKWARD;

                double autoAngle;
                if (pathDirection == targetDirection) {
                    autoAngle = pathDirection == Direction.FORWARD ? forwardAngle : backwardAngle;
                } else {
                    autoAngle = targetDirection == Direction.FORWARD ? forwardAngle : backwardAngle;
                }

                return new PurePursuitTarget(robot.distanceTo(getEndPoint()), autoAngle);
            } else {
                if (i == endSegment.size() - 1) {
                    extendedFinished = true;
                    targetDirection = getTargetDirection(robot, getEndPoint());
                    return new PurePursuitTarget(robot.distanceTo(getEndPoint()), endHeading);
                }
            }
        }
        return new PurePursuitTarget(0.0, robot.getH());
    }

    private Direction getTargetDirection(Pose robot, Point intersection) {
        double robotAngle = AngleUnit.normalizeRadians(robot.getH());
        double forwardAngle = -intersection.subt(robot).atan();
        double backwardAngle = AngleUnit.normalizeRadians(forwardAngle + Math.PI);

        return isInFront(robotAngle, forwardAngle, backwardAngle) ? Direction.FORWARD : Direction.BACKWARD;
    }

    public boolean isPathFinished(){
        return finished;
    }

    public boolean isExtendedFinished() {
        return extendedFinished;
    }

    public Point getEndPoint(){
        return points.get(points.size() - 1);
    }

    public Point getBeforeEndPoint() {return points.get(points.size() - 2);}

    public double getEndHeading() {return endHeading;}

    public double getRadius(){
        return lookahead;
    }

    public Direction getTargetDirection() {
        return targetDirection;
    }

    public Direction getPathDirection() {
        return pathDirection;
    }

    public ArrayList<Point> getCurrentPath() {return currentPath;}

    public PurePursuitPath setFinishedFalse() {
        this.finished = false;
        this.targetIdx = 1;
        return this;
    }

    private boolean isInFront(double robot, double forward, double backward) {
        return Math.abs(AngleUnit.normalizeRadians(robot - forward)) <
                Math.abs(AngleUnit.normalizeRadians(robot - backward));
    }

//    public PurePursuitPath inject(double spacing) {
//        if (spacing <= 0) throw new IllegalArgumentException("Spacing must be positive");
//        ArrayList<Point> original = new ArrayList<>(points);
//        ArrayList<Point> newList = new ArrayList<>();
//        int segmentCount = original.size() - 1;
//        for (int i = 0; i < segmentCount; i++) {
//            Point segStart = original.get(i);
//            Point segEnd = original.get(i + 1);
//            ArrayList<Point> temp = new ArrayList<>();
//            addSegment(segStart, segEnd, temp, spacing);
//            temp.add(segEnd);
//            if (i > 0) {
//                temp.remove(0);
//            }
//            newList.addAll(temp);
//        }
//        points = newList;
//
//        return this;
//
//        //TODO: consider adding tangent end heading re-calculation after injecting?
//    }
//
//    private void addSegment(Point start, Point end, ArrayList<Point> temp, double spacing) {
//        Vector2D vector = end.subt(start).toVector2D();
//        double dist = vector.magnitude();
//        if (dist == 0) return;
//        int pointsCount = (int) Math.ceil(dist / spacing);
//        Vector2D unit = vector.unit().mult(dist / pointsCount);
//        for (int j = 0; j < pointsCount; j++) {
//            if (j == 0) {
//                temp.add(start);
//            } else {
//                Vector2D newVector = unit.mult(j);
//                Point p = start.toVector2D().add(newVector).getAsPoint();
//                temp.add(p);
//            }
//        }
//    }
//
//    public PurePursuitPath smooth(double a, double b, double tolerance) {
//        if (points.size() < 3) return this; // Nothing to smooth for fewer than 3 points
//        ArrayList<Point> originalPath = new ArrayList<>();
//        for (Point w : points) {
//            Point clonedP;
//            clonedP = new Point(w.getX(), w.getY());
//            originalPath.add(clonedP);
//        }
//        ArrayList<Point> newPath = new ArrayList<>();
//        for (Point w : points) {
//            Point clonedP;
//            clonedP = new Point(w.getX(), w.getY());
//            newPath.add(clonedP);
//        }
//
//        double change = tolerance;
//        int size = newPath.size();
//        while (change >= tolerance) {
//            change = 0.0;
//            for (int i = 1; i < size - 1; i++) {
//                Point oldWp = originalPath.get(i);
//                Point currWp = newPath.get(i);
//                Point prevWp = newPath.get(i - 1);
//                Point nextWp = newPath.get(i + 1);
//
//                double oldX = currWp.getX();
//                double oldY = currWp.getY();
//
//                double newX = currWp.getX()
//                        + a * (oldWp.getX() - currWp.getX())
//                        + b * (prevWp.getX() + nextWp.getX() - 2 * currWp.getX());
//
//                double newY = currWp.getY()
//                        + a * (oldWp.getY() - currWp.getY())
//                        + b * (prevWp.getY() + nextWp.getY() - 2 * currWp.getY());
//
//                currWp.x = newX;
//                currWp.y = newY;
//
//                change += Math.abs(oldX - newX) + Math.abs(oldY - newY);
//            }
//        }
//        points = newPath;
//        return this;
//
//        //TODO: consider adding tangent end heading re-calculation after injecting?
//    }

    public static class PurePursuitTarget {
        private final double distanceError;
        private final double targetAngle;

        public PurePursuitTarget(double distanceError, double targetAngle) {
            this.distanceError = distanceError;
            this.targetAngle = targetAngle;
        }

        public double getDistanceError() {
            return this.distanceError;
        }

        public double getTargetAngle() {
            return this.targetAngle;
        }
    }
}
