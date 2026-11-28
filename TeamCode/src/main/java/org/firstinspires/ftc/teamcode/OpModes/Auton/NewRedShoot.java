package org.firstinspires.ftc.teamcode.OpModes.Auton;

import static org.firstinspires.ftc.teamcode.Utility.Robot.Robot.revTime;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.OpModes.Auton.Utils.NewPathing;
import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;

@Autonomous(name = "NewRedShoot", group = "Autonomous")
public class NewRedShoot extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(hardwareMap);
        NewPathing path = new NewPathing();
        RobotStorage.getInstance().setRed(true);
        robot.drivetrain.updateTelemetry(new TelemetryPacket());
        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startZ);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = dashboard.getTelemetry();

        waitForStart();


        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startZ);

        Actions.runBlocking(robot.autonLoop(
                new SequentialAction(
                        new SleepAction(revTime),
                robot.collectorUpAuton(),
                robot.shootFinal(),

                robot.intakePathTimedWAIT(path.intakeGarden, 3, 1, 1, 60, true, 1),
                robot.intakeInPlace(1),
                robot.intakePathTimed(path.shootGarden, 3, 0.5, 1, 60, true, 1),

                robot.shootFinal(),

                robot.collectorDownAuton(),
                robot.intakePathTimedWAIT(path.intakeFlower, 3, 0, 0, 60, true, 1),
                        robot.intakeInPlace(0.5),
                robot.intakePathTimed(path.shootFlower, 3, 0.5, 1, 60, true, 1),
                robot.collectorUpAuton(),
                robot.shootFinal(),


                robot.intakePathTimed(path.intakeFlower2P1, 2, 1, 1, 24, true, 1),
                        robot.collectorDownAuton(),
                robot.intakePathTimedWAIT(path.intakeFlower2P2, 2, 0, 0, 24, true, 1),
                        robot.intakeInPlace(0.5),

                robot.intakePathTimed(path.shootFlower2P1, 3, 0.5, 1, 60, true, 1),
                robot.intakePathTimed(path.shootFlower2P2, 3, 0.5, 1, 60, true, 1),
                robot.collectorUpAuton(),
                robot.shootFinal(),

                robot.followPathTimed(path.goPark, 4, 1, 1, 36, true)
        )));
    }
}
//
//package org.firstinspires.ftc.teamcode.OpModes.Auton;
//
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.acmerobotics.roadrunner.SequentialAction;
//import com.acmerobotics.roadrunner.SleepAction;
//import com.acmerobotics.roadrunner.ftc.Actions;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.firstinspires.ftc.teamcode.OpModes.Auton.Utils.NewPathing;
//import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
//import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;
//
//@Autonomous(name = "NewRedShoot", group = "Autonomous")
//public class NewRedShoot extends LinearOpMode {
//    @Override
//    public void runOpMode() throws InterruptedException {
//        Robot robot = new Robot(hardwareMap);
//        NewPathing path = new NewPathing();
//        RobotStorage.getInstance().setRed(true);
//        robot.drivetrain.updateTelemetry(new TelemetryPacket());
//        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startZ);
//
//        waitForStart();
//
//
//        robot.drivetrain.setInitialPose(path.startX, path.startY, path.startZ);
//
//        Actions.runBlocking(robot.autonLoop(new SequentialAction(
//                robot.shootAuton(),
//                robot.stopShooterMotors(),
//                robot.followPathTimed(path.goPark, 4, 1, 1, 12, true)
////                robot.shootPath(path.preload, 2, 2, 1.5, robot.maxSpeed, false),
////                robot.intakePathTimed(path.intake, 3, 2, 2, robot.maxSpeed, false, 1),
////                robot.shootPath(path.shootIntake, 3, 2, 2, robot.maxSpeed, false),
////                robot.followPathTimed(path.park, 3, 2, 2, robot.maxSpeed, false)
//        )));
//    }
//}

