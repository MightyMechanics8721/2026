//package org.firstinspires.ftc.teamcode.OpModes.TeleOp;
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.Action;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
//import java.util.HashMap;
//import java.util.Map;
//
//@TeleOp(name="Testing")
//@Config
//public class TestTeleOp extends LinearOpMode {
//    public static double targetX = 64;
//    public static double targetY = -12;
//    private Map<String, Action> run = new HashMap<>();
//
//    @Override
//    public void runOpMode() {
//        FtcDashboard dashboard = FtcDashboard.getInstance();
//        TelemetryPacket packet = new TelemetryPacket();
//        Robot robot = new Robot(hardwareMap);
//
//        waitForStart();
//
//        while (opModeIsActive()) {
//            robot.drivetrain.clearBulkCache();
//
//            //TODO ----- DRIVETRAIN ------
//                run.put("DRIVETRAIN", robot.drivetrain.manualControl(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
//
//
//
//            //TODO ----- SHOOTER -----
//
//            if (gamepad1.right_trigger > 0.15) {
//                run.put("SHOOTER", robot.setShooterMotors(robot.shooterVelocity));
//            } else {
//                run.put("SHOOTER", robot.stopShooterMotors());
//            }
//
//
//            //TODO ----- TRANSFER -----
//
//            if (gamepad1.left_trigger > 0.15) {
//                run.put("TRANSFER", robot.setTransfer(robot.transferSpeed));
//            } else {
//                run.put("TRANSFER", robot.setTransfer(0.0));
//            }
//
//            //TODO ----- TELEMETRY -----
//
//            packet.put("Velocity", robot.getShooterSpeed());
//            packet.put("Target Velocity", robot.shooterVelocity);
//
//
//            HashMap<String, Action> newActions = new HashMap<>();
//            for (Map.Entry<String, Action> entry : run.entrySet()) {
//                if (entry.getValue().run(packet)) {
//                    newActions.put(entry.getKey(), entry.getValue());
//                }
//            }
//            run = newActions;
//
//            dashboard.sendTelemetryPacket(packet);
//            telemetry.update();
//        }
//    }
//}
