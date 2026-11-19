package org.firstinspires.ftc.teamcode.tools;

public class Point {

    public double x;
    public double y;
    public double theta;

    public String eventType = "";

    public Point(double xp, double yp, double thetap){
        x = xp;
        y = yp;
        theta = thetap;
    }

    public Point(double xp, double yp, double thetap, String eventTypep){
        x = xp;
        y = yp;
        theta = thetap;
        eventType = eventTypep;
    }

}
