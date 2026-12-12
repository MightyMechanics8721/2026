package org.firstinspires.ftc.teamcode.Mechanisms.MotorController;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utility.Actuators.DcMotorAdvanced;

import java.util.HashMap;

public class MotorController {
    private double MAX_VOLTAGE = 12.5;
    private double ACCEPTABLE_POWER_DIFF = 0.001;
    private final HashMap<String, DcMotorAdvanced> motors = new HashMap<>();

    public MotorController(HardwareMap hardwareMap, String[] motorNames, boolean currentCompensation) {
        for (String motorName : motorNames) {
            this.motors.put(
                    motorName,
                    new DcMotorAdvanced(
                            hardwareMap.get(DcMotorEx.class, motorName), MAX_VOLTAGE, ACCEPTABLE_POWER_DIFF, currentCompensation)
            );
        }
    }
}
