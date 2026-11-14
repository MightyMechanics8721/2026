//package org.firstinspires.ftc.teamcode.OpModes.Auton;
//
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.SequentialAction;
//import com.acmerobotics.roadrunner.ftc.Actions;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
//import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;
//import org.firstinspires.ftc.teamcode.OpModes.Auton.Utils.Pathing;
//
//@Autonomous(name = "SelectShoot", group = "Autonomous")
//public class SelectShoot extends LinearOpMode {
//    @Override
//    public void runOpMode() throws InterruptedException {
//        Robot robot = new Robot(hardwareMap);
//        robot.drivetrain.setTelemetry(new TelemetryPacket());
//        boolean isRed = false;
//
//        while (!isStarted() && !isStopRequested()) {
//            if (gamepad1.square) {
//                isRed = true;
//            } else if (gamepad1.x) {
//                isRed = false;
//            }
//            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
//            telemetry.addLine("X for Blue, Square for Red");
//            telemetry.update();
//        }
//
//        Pathing path = new Pathing(isRed);
//        RobotStorage.getInstance().setRed(isRed);
//
//        waitForStart();
//
//        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startHeading);
//            Actions.runBlocking(robot.autonLoop(new SequentialAction(
//                    robot.shootPath(path.preload, 2, 2, 1.5, robot.maxSpeed, true),
//                    robot.intakePathTimed(path.intake, 3, 2, 2, robot.maxSpeed, true, 1),
//                    robot.shootPath(path.shootIntake, 3, 2, 2, robot.maxSpeed, true),
//                    robot.followPathTimed(path.park, 3, 2, 2, robot.maxSpeed, true)
//            )));
//    }
//}
