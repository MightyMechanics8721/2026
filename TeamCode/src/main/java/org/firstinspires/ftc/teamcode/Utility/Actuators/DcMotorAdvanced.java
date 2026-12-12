package org.firstinspires.ftc.teamcode.Utility.Actuators;


import static com.acmerobotics.roadrunner.Math.clamp;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Utility.Sensors.Battery;

import java.util.ArrayList;


public class DcMotorAdvanced {
    private final double powerThreshold;
    private final DcMotorEx motor;
    private final double maxVoltage;
    private double previousPower = 0;
    private boolean currentDetection = false;
    private boolean isTripped = false;

    private final ElapsedTime timer = new ElapsedTime();
    private final double CURRENT_MONITOR_TIME = 0.5; // s

    private final double CURRENT_THRESHOLD_PER = 17.5; // amps
    private double current = 0;

    private static ArrayList<String> currentMonitored = new ArrayList<>();


    public DcMotorAdvanced(DcMotorEx motor, double maxVoltage, double powerThreshold) {
        this.motor = motor;
        this.maxVoltage = maxVoltage;
        this.powerThreshold = powerThreshold;
    }
    public DcMotorAdvanced(DcMotorEx motor, double maxVoltage, double powerThreshold, boolean currentMonitored) {
        this.motor = motor;
        this.maxVoltage = maxVoltage;
        this.powerThreshold = powerThreshold;
        this.currentDetection = currentMonitored;

    }
    private double time = 0;
    private double monitorAt = 0.1;
    private boolean currentDetected(){
        time = timer.seconds();
        if (time >= monitorAt) {
            current += getCurrent(CurrentUnit.AMPS);
            monitorAt += 0.1;
            if(time >= CURRENT_MONITOR_TIME){
                if(current/(CURRENT_MONITOR_TIME/0.1) > CURRENT_THRESHOLD_PER){
                    timer.reset();
                    monitorAt = 0.1;
                    current = 0;
                    return true; //over current
                } else{
                    timer.reset();
                    monitorAt = 0.1;
                    current = 0;
                }
            }
        }
        return false;
    }

    public void setPower(double power) {
        power = clamp(power, -1, 1);
        power = maxVoltage / Battery.getInstance().getVoltage() * power;

        if (power == 0) {
            isTripped = false;
        }
        if(currentDetected() && currentDetection) {
            isTripped = true;
        }
        if (isTripped) {
            power = 0;
        }
        if (Math.abs(power - previousPower) > this.powerThreshold) {
            motor.setPower(power);
        }
        previousPower = power;

    }



    public DcMotorSimple.Direction getDirection() {
        return motor.getDirection();
    }

    public void setDirection(DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
    }

    /**
     * @return ticks/sec
     */
    public double getVelocity() {
        return motor.getVelocity();
    }

    /**
     * ticks/sec
     */
    public void setVelocity(double angularRate) {
        motor.setVelocity(angularRate);
    }

    /**
     * @return desired unit /sec
     */
    public double getVelocity(AngleUnit unit) {
        return motor.getVelocity(unit);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
        motor.setZeroPowerBehavior(zeroPowerBehavior);
    }

    public void setMode(DcMotor.RunMode mode) {
        motor.setMode(mode);
    }

    /**
     * @return current consumed by motor (currentUnit)
     */
    public double getCurrent(CurrentUnit currentUnit) {
        return motor.getCurrent(currentUnit);
    }
}
