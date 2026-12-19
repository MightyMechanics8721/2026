package org.firstinspires.ftc.teamcode.Utility.Actuators.MotorController;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utility.Actuators.DcMotorAdvanced;

import java.util.HashMap;

public class MotorController {
    private double MAX_VOLTAGE = 12.5;
    private double ACCEPTABLE_POWER_DIFF = 0.001;
    private static final HashMap<String, DcMotorAdvanced> motors = new HashMap<>();

    public MotorController(HardwareMap hardwareMap, String[] motorNames, double currentThreshold) {
        for (String motorName : motorNames) {
            motors.put(
                    motorName,
                    new DcMotorAdvanced(
                            hardwareMap.get(DcMotorEx.class, motorName), MAX_VOLTAGE, ACCEPTABLE_POWER_DIFF, currentThreshold)
            );
        }
    }

    public void setPower(double[] power, String[] motors){
        for(int i = 0; i < motors.length; i++){
            MotorController.motors.get(motors[i]).setPower(power[i]);
        }
    }
    public void setPower(double power, String... motors){
        for(String motor : motors){
            MotorController.motors.get(motor).setPower(power);
        }
    }


    public void setDirection(String motor, DcMotorSimple.Direction direction){
        motors.get(motor).setDirection(direction);
    }
    public void setZeroPowerBehavior(String[] motors, DcMotor.ZeroPowerBehavior zeroPowerBehavior){
        for(String motor : motors){
            MotorController.motors.get(motor).setZeroPowerBehavior(zeroPowerBehavior);
        }
    }
    public void setMode(String[] motors, DcMotor.RunMode runMode){
        for(String motor : motors){
            MotorController.motors.get(motor).setMode(runMode);
        }
    }



    public double getCurrent(String... motors){
        double x = 0;
        for(String motor : motors){
            x += MotorController.motors.get(motor).getCurrent();
        }
        return x;
    }
    public static double getTotalCurrent(){
        double x = 0;
        for(DcMotorAdvanced motor : motors.values()){
            x += motor.getCurrent();
        }
        return x;
    }
}
