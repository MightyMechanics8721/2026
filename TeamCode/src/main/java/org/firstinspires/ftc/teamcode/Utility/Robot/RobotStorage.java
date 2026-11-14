package org.firstinspires.ftc.teamcode.Utility.Robot;

// singleton for bot pose and alliance, auton saves them and teleop reads them at init
// static so it survives between opmodes on the robot controller
public class RobotStorage {
    private static RobotStorage instance;

    private double x  = 0;
    private double y = 0;
    private double heading = 0;
    private boolean isRed = false;

    private RobotStorage(){}

    public static RobotStorage getInstance() {
        if (instance == null) {
            instance = new RobotStorage();
        }
        return instance;
    }

    /** @param heading degrees */
    public void setPose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public void setRed(boolean isRed) {
        this.isRed = isRed;
    }

    public boolean isRed() {
        return isRed;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    /** @return heading in degrees */
    public double getHeading() {
        return heading;
    }
}
