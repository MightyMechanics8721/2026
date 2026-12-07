//package org.firstinspires.ftc.teamcode.Mechanisms.Collector;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//
//@Autonomous(name="TestCollector")
//public class TestCollector extends LinearOpMode {
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//
//        Collector collector = new Collector(hardwareMap);
//
//        waitForStart();
//
//        while(opModeIsActive()){
//            if(gamepad1.cross){
//                collector.upCollector();
//            } else{
//                collector.downCollector();
//            }
//
//        }
//    }
//}
