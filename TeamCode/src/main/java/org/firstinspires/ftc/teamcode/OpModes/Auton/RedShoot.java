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
//@Autonomous(name = "RedShoot", group = "Autonomous")
//public class RedShoot extends LinearOpMode {
//    @Override
//    public void runOpMode() throws InterruptedException {
//        Robot robot = new Robot(hardwareMap);
//        Pathing path = new Pathing(true);
//        RobotStorage.getInstance().setRed(true);
//        robot.drivetrain.updateTelemetry(new TelemetryPacket());
//        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startHeading);
//
//        waitForStart();
//
//
//        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startHeading);
//
//        Actions.runBlocking(robot.autonLoop(new SequentialAction(
//                robot.shootPath(path.preload, 2, 2, 1.5, robot.maxSpeed, false),
//                robot.intakePathTimed(path.intake, 3, 2, 2, robot.maxSpeed, false, 1),
//                robot.shootPath(path.shootIntake, 3, 2, 2, robot.maxSpeed, false),
//                robot.followPathTimed(path.park, 3, 2, 2, robot.maxSpeed, false)
//        )));
//    }
//}
