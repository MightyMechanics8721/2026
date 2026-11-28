package org.firstinspires.ftc.teamcode.Mechanisms.Collector;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Utility.Actuators.ServoAdvanced;

@Config
public class Collector {
    private final ServoAdvanced servoL;
    private final ServoAdvanced servoR;
    public static double open = 1;
    public static double close = 0.6;
    public Collector(HardwareMap hardwareMap){
        servoR = new ServoAdvanced(hardwareMap.get(Servo.class, "cR"));
        servoL = new ServoAdvanced(hardwareMap.get(Servo.class, "cL"));
    }

    /** pos  0-1 */
    public void upCollector(){
        servoL.setPosition(open);
        servoR.setPosition(open);
    }
    public void downCollector(){
        servoL.setPosition(close);
        servoR.setPosition(close);
    }

}
