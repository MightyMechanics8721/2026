package org.firstinspires.ftc.teamcode.OpModes.TeleOp;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;

@TeleOp(name="TeleOp")
@Config
public class MainTeleOp extends LinearOpMode {
    public static double targetX = 64;
    public static double targetY = 12;
    FtcDashboard dashboard;
    @Override
    public void runOpMode() {
        dashboard = FtcDashboard.getInstance();
        Robot robot = new Robot(hardwareMap);
        int side = RobotStorage.getInstance().isRed() ? 1 : -1;
        TelemetryPacket packet = new TelemetryPacket();
        robot.drivetrain.updateTelemetry(packet);
        robot.loadPose();

        packet.put("Velocity", robot.getShooterSpeed());
        packet.put("Target Velocity", Robot.shooterVelocity);

        waitForStart();

        robot.loadPose();

        while (opModeIsActive()) {
            robot.drivetrain.clearBulkCache();
            robot.drivetrain.localize();
            robot.drivetrain.updateTelemetry(packet);

            //TODO ----- DRIVETRAIN ------

            if (gamepad1.cross) {
                robot.driveToPose(targetX, targetY * side, 0, 1, 1);
                robot.setShooterVelocity(Robot.shooterVelocity);
            } else if (gamepad1.square) {
                robot.driveToPose(-targetX, targetY * side, 180, 1, 1);
                robot.setShooterVelocity(Robot.shooterVelocity);

            } else {
                robot.drivetrain.manualControl(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

                //TODO ----- SHOOTER -----

                if (gamepad1.right_trigger > 0.15) {
                    robot.setShooterVelocity(Robot.shooterVelocity);
                    robot.openHS();
                } else if (gamepad2.right_trigger > 0.15) {
                    robot.setShooterVelocity(Robot.shooterVelocity);
                    robot.openHS();
                } else {
                    robot.setShooterVelocity(Robot.shooterVelocity/4);
                    robot.closeHS();
                }
            }

            //TODO ----- TRANSFER -----

            if (gamepad1.right_bumper) {
                robot.setTransferPower(-Robot.transferSpeed);
            } else {
                if (gamepad1.left_trigger > 0.15) {
                    robot.setIndexerPower(Robot.transferSpeed);
                } else {
                    robot.setIndexerPower(0);
                }
                if (gamepad1.left_bumper) {
                    robot.setIntakePower(Robot.transferSpeed);
                } else {
                    robot.setIntakePower(0);
                }
            }

            //TODO ----- TELEMETRY -----

            packet.put("Velocity", robot.getShooterSpeed());
            packet.put("Target Velocity", Robot.shooterVelocity);

            dashboard.sendTelemetryPacket(packet);
            telemetry.update();
        }
        }
    }
