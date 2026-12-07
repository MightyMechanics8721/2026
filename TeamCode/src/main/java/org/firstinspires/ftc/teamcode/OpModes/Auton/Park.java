package org.firstinspires.ftc.teamcode.OpModes.Auton;

import static org.firstinspires.ftc.teamcode.Utility.Robot.Robot.revTime;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Geometry.Path;
import org.firstinspires.ftc.teamcode.OpModes.Auton.Utils.NewPathing;
import org.firstinspires.ftc.teamcode.Utility.Robot.Robot;
import org.firstinspires.ftc.teamcode.Utility.Robot.RobotStorage;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name = "Park")
public class Park extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(hardwareMap);
        robot.drivetrain.updateTelemetry(new TelemetryPacket());
        robot.drivetrain.setInitialPose(0, 0, 0);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = dashboard.getTelemetry();


        double[][] park = {{0, 0}, {10, 0}};
        Path path = new Path(park, 0, false, false);

        waitForStart();

        robot.drivetrain.setInitialPose(0, 0, 0);
        Actions.runBlocking(robot.autonLoopPark(
                robot.followPathTimed(path,
                10, 1, 1, 100, true)));

    }
}

