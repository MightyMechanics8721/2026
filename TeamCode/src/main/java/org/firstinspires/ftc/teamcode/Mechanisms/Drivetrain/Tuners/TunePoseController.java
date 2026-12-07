//package org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Tuners;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.ejml.simple.SimpleMatrix;
//import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Drivetrain;
//import org.firstinspires.ftc.teamcode.Utility.Sensors.Battery;
//
//@Config
//@Autonomous(name = "Tune Pose Controller", group = "TeleOp")
//public class TunePoseController extends LinearOpMode {
//    public static double targetXPosition = 0;
//    public static double targetYPosition = 0;
//    public static double targetZPosition = 0;
//
//    public static double positionThreshold = 0.0;
//    public static double angleThreshold = Math.toRadians(0.0);
//
//    public static boolean useStoppingDistance = true;
//
//
//    FtcDashboard dashboard;
//
//    @Override
//    public void runOpMode() {
//        dashboard = FtcDashboard.getInstance();
//        Battery.initialize(hardwareMap);
//        Battery battery = Battery.getInstance();
//        Drivetrain drivetrain = new Drivetrain(hardwareMap);
//        TelemetryPacket packet = new TelemetryPacket();
//        drivetrain.updateTelemetry(packet);
//        drivetrain.setInitialPose(0, 0, 0);
//        dashboard.sendTelemetryPacket(packet);
//
//        waitForStart();
//        drivetrain.setInitialPose(0, 0, 0);
//        while (opModeIsActive()) {
//            SimpleMatrix desiredPose = new SimpleMatrix(
//                    new double[][]{
//                            new double[]{targetXPosition},
//                            new double[]{targetYPosition},
//                            new double[]{Math.toRadians(targetZPosition)}
//                    }
//            );
//
//            packet = new TelemetryPacket();
//            if (gamepad1.right_trigger > 0.1) {
//                drivetrain.goToPose(
//                        desiredPose,
//                        positionThreshold,
//                        angleThreshold,
//                        useStoppingDistance
//                ).run(packet);
//            } else {
//                drivetrain.stopMotors().run(packet);
//            }
//            packet.put("x", drivetrain.state.get(0));
//
//            packet.put("y", drivetrain.state.get(1));
//
//            packet.put("z", Math.toDegrees(drivetrain.state.get(2)));
//
//            dashboard.sendTelemetryPacket(packet);
//        }
//    }
//}