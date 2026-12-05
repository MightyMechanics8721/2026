package org.firstinspires.ftc.teamcode.OpModes.TeleOp;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;

@TeleOp(name="TeleOp")
@Config
public class  MainTeleOp extends LinearOpMode {
    public static double targetX = 64;
    public static double targetY = 12;
    public static double targetZ = 180;
    FtcDashboard dashboard;
    TelemetryPacket packet;
    @Override
    public void runOpMode() {
        dashboard = FtcDashboard.getInstance();
        Robot robot = new Robot(hardwareMap);
        int side = RobotStorage.getInstance().isRed() ? 1 : -1;
        packet = new TelemetryPacket();
//        robot.drivetrain.updateTelemetry(packet);
        robot.loadPose();

        packet.put("Velocity", robot.getShooterSpeed());
        packet.put("Target Velocity", Robot.shooterVelocity);

        dashboard.sendTelemetryPacket(packet);

        waitForStart();

        robot.loadPose();

        while (opModeIsActive()) {
            robot.drivetrain.clearBulkCache();
            robot.drivetrain.localize();
//            robot.drivetrain.updateTelemetry(packet);

            //TODO ----- DRIVETRAIN ------

//            if (gamepad1.cross) {
//                robot.driveToPose(targetX, targetY * side, targetZ, 1, 1);
//                robot.setShooterVelocity(Robot.shooterVelocity);
//            } else if (gamepad1.circle) {
//                robot.driveToPose(-targetX, targetY * side, 180-targetZ, 1, 1);
//                robot.setShooterVelocity(Robot.shooterVelocity);
//
//            } else {
                robot.drivetrain.manualControl(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

                //TODO ----- SHOOTER -----

                if (gamepad1.right_trigger > 0.15) {
                    robot.setShooterVelocity(Robot.shooterVelocity);
                } else if (gamepad2.right_trigger > 0.15) {
                    robot.setShooterVelocity(Robot.shooterVelocity);
                } else {
                    robot.stopShooter();
                }
//            }

            //TODO ----- TRANSFER -----

            if(gamepad2.left_bumper) {
                robot.setTransferPower(Robot.transferSpeedShoot);
                robot.openHS();
            } else if (gamepad1.right_bumper){
                robot.setTransferPower(-robot.transferSpeed);
                robot.closeHS();
            } else{
                if (gamepad1.left_trigger > 0.15) {
                    robot.setIndexerPower(robot.transferSpeed);
                    robot.closeHS();
                } else {
                    robot.setIndexerPower(0);
                    robot.closeHS();
                }
                if (gamepad1.left_bumper) {
                    robot.setIntakePower(robot.transferSpeed);
                    robot.closeHS();
                } else {
                    robot.setIntakePower(0);
                    robot.closeHS();
                }
            }


            //TODO ----- COLLECTOR -----

            if(gamepad2.cross){
                robot.collectorDown();
            } else{
                robot.collectorUp();
            }

            //TODO ----- RUMBLE -----

//            if(robot.getShoot()){
//                gamepad2.rumbleBlips(1);
//            }

//            if(gamepad2.cross){
//                targetX = robot.drivetrain.getPose().get(0);
//                targetY = robot.drivetrain.getPose().get(1);
//                targetZ = robot.drivetrain.getPose().get(2);
//
//            }
            //TODO ----- TELEMETRY -----

            packet.put("Velocity", robot.getShooterSpeed());
            packet.put("Target Velocity", Robot.shooterVelocity);

            dashboard.sendTelemetryPacket(packet);
        }
        }
    }
