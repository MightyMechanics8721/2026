package org.firstinspires.ftc.teamcode.Mechanisms.Transfer;

import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanisms.MotorController.MotorController;
import org.firstinspires.ftc.teamcode.Utility.Actuators.DcMotorAdvanced;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private final MotorController transferMotorsController;
    private final String[] transferMotors = {"i1", "i2"};


    /**
     * Constructs a new Shooter mechanism and initializes its motor controller.
     *
     * @param hardwareMap the FTC HardwareMap used to retrieve motor hardware
     */
    public Transfer(HardwareMap hardwareMap) {
        transferMotorsController = new MotorController(hardwareMap, transferMotors, true);
        transferMotorsController.setDirection(transferMotors[0], DcMotorSimple.Direction.REVERSE);
        transferMotorsController.setDirection(transferMotors[1], DcMotorSimple.Direction.FORWARD);
    }
    public void setTransferPower(double p1, double p2){
        setIntakePower(p1);
        setIndexerPower(p2);
    }
    public void setIntakePower(double power){
        transferMotorsController.setPower(power, transferMotors[0]);
    }
    public void setIndexerPower(double power){
        transferMotorsController.setPower(power, transferMotors[1]);
    }



}