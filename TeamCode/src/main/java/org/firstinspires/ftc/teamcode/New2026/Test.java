package org.firstinspires.ftc.teamcode.New2026;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.Utility.Actuators.DcMotorAdvanced;
import org.firstinspires.ftc.teamcode.Utility.Sensors.Battery;

@TeleOp(name="CurrentTest")
@Config
public class Test extends LinearOpMode {
    FtcDashboard dashboard;
    public static double divisor = 1;
    private double maxCurrent = 0;
    private double current = 0;
    DcMotorAdvanced motor;

    @Override
    public void runOpMode() throws InterruptedException {
        dashboard = FtcDashboard.getInstance();
        TelemetryPacket packet = new TelemetryPacket();
        Battery.initialize(hardwareMap);
        motor = new DcMotorAdvanced(hardwareMap.get(DcMotorEx.class, "T"), Drivetrain.THRESHOLD_PARAMETERS.maxVoltage,
                Drivetrain.THRESHOLD_PARAMETERS.acceptablePowerDifference, true
        );
        waitForStart();

        while(opModeIsActive()){
            motor.setPower(gamepad1.left_stick_x/divisor);
            current = motor.getCurrent(CurrentUnit.AMPS);
            if(gamepad1.cross){
                maxCurrent = 0;
            }
            if(maxCurrent < current){
                maxCurrent = current;
            }
            packet.put("Gamepad_Y", gamepad1.left_stick_x / divisor);
            packet.put("Current", current);
            packet.put("maxCurrent", maxCurrent);
            packet.put("overCurrent", motor.getOverCurrent());
            packet.put("overCurrentRAW", motor.currentDetectionAlex());

            dashboard.sendTelemetryPacket(packet);
        }
    }
}
