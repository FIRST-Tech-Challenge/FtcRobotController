package org.firstinspires.ftc.teamcode.Components;

import org.firstinspires.ftc.teamcode.tools.Point;

import java.util.ArrayList;

public class Pathfinder {

    // FINALS

    public final double buffer = 20.0;
    public final double thetaBuffer = 10.0;
    public final double damp = 0.5;
    public final double velocityBuffer = 5.0;

    public final double maxRange = 50.0;
    public final double maxHeading = 45.0;

    // DATA VARIABLES

    public double tarX;
    public double tarY;
    public double tarHead;

    public double x = 0.0;
    public double y = 0.0;
    public double theta = 0.0;

    public double dx = 0.0;
    public double dy = 0.0;
    public double dTheta = 0.0;

    public double xMov;
    public double yMov;
    public double headMov;

    public boolean isAtTarPos = true;

    // OPERATING VARIABLES

    public boolean isRunning = true;
    public boolean runQueue = false;
    public ArrayList<Point> queueList = new ArrayList<>();

    public Pathfinder()
    {

    }

    public void update(Point pos)
    {
        dx = pos.x - x;
        dy = pos.y - y;
        dTheta = pos.theta - theta;

        x = pos.x;
        y = pos.y;
        theta = pos.theta;

        if (isRunning){
            moveToTarget();
        }
        if (runQueue){
            continueQueue();
        }

        isAtTarPos = checkTarPos();
    }


    public void setTargetPos(Point target)
    {
        tarX = target.x;
        tarY = target.y;
        tarHead = target.theta;

        isAtTarPos = checkTarPos();
    }

    public boolean checkTarPos()
    {
        return Math.abs(tarX-x) <= buffer
                && Math.abs(tarY-y) <= buffer
                && Math.abs((tarHead%360)-(theta%360)) <= thetaBuffer
                && Math.abs(dx) <= velocityBuffer
                && Math.abs(dy) <= velocityBuffer
                && Math.abs(dTheta) <= velocityBuffer;
    }


    public void moveToTarget()
    {
        double lastX = xMov;
        double lastY = yMov;
        double lastHead = headMov;

        if(!checkTarPos()){

            double headDist = (tarHead%360)-(theta%360);

            xMov = Math.min(maxRange, Math.max(((Math.floor(Math.abs(tarX-x)))/maxRange)*(1.0/10.0), 0.05));
            yMov = Math.min(maxRange, Math.max(((Math.floor(Math.abs(tarY-y)))/maxRange)*(1.0/10.0), 0.05));
            headMov = Math.min(maxHeading, Math.max((Math.floor(Math.abs(headDist))/maxHeading)*(1.0/5.0),0.1));

            if(tarX-x < 0)
            {
                xMov *= -1;
            }
            if(tarY-y < 0)
            {
                yMov *= -1;
            }
            //Reversing this for fun
            if(headDist > 0)
            {
                headMov *= -1;
            }

            xMov -= (xMov-lastX)*damp;
            yMov -= (yMov-lastY)*damp;
            headMov -= (headMov-lastHead)*damp;

        }
        else {
            xMov = 0;
            yMov = 0;
            headMov = 0;
        }
    }

    public void runEvent(String event)
    {
        switch (event)
        {
            case "":
                break;
        }

        eventing = true;


    }

    public int count = 0;
    public boolean eventing = false;

    public void continueSequence(ArrayList<Point> targets)
    {
        setTargetPos(targets.get(count));

        if(!checkTarPos())
        {
            isRunning = true;
        }
        else if (targets.get(count).eventType != "")
        {
            isRunning = false;
            runEvent(targets.get(count).eventType);
        }
        else
        {
            isRunning = false;
            eventing = false;
        }

        if(checkTarPos() && !eventing){
            eventing = true;
            count += 1;

            if(count >= targets.size())
            {
                count = targets.size();
            }

        }

    }

    public void addQueue(Point newItem)
    {
        queueList.add(newItem);
    }

    public void continueQueue()
    {
        if(!queueList.isEmpty()) {
            setTargetPos(queueList.get(0));
            moveToTarget();

            if (checkTarPos()) {
                queueList.remove(0);
            }
        }
    }

}
