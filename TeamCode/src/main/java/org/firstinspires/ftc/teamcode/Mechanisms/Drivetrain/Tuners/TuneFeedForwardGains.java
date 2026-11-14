//package org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Tuners;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.ejml.simple.SimpleMatrix;
//import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Drivetrain;
//import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Models.MecanumKinematicModel;
//import org.firstinspires.ftc.teamcode.Utility.Sensors.Battery;
//import org.firstinspires.ftc.teamcode.Utility.Utils.Planners.MotionProfile;
//
//@Config
//@Autonomous(name = "Tune Feed Forward", group = "Autonomous")
//public class TuneFeedForwardGains extends LinearOpMode {
//    public static double maxAcceleration = 50.0;
//    public static double maxVelocity = 60;
//    public static double maxDistance = 84;
//
//    @Override
//    public void runOpMode() {
//        Battery.initialize(hardwareMap);
//        Drivetrain drivetrain = new Drivetrain(hardwareMap);
//        MecanumKinematicModel mecanumKinematicModel = new MecanumKinematicModel(Drivetrain.MECHANICAL_PARAMETERS);
//        FtcDashboard dashboard = FtcDashboard.getInstance();
//        telemetry = dashboard.getTelemetry();
//        ElapsedTime looptime = new ElapsedTime();
//        ElapsedTime lapTime = new ElapsedTime();
//        MotionProfile motionProfile = new MotionProfile(
//                maxDistance,
//                maxVelocity,
//                maxAcceleration,
//                maxAcceleration,
//                false
//        );
//
//        MotionProfile reverseMotionProfile = new MotionProfile(
//                maxDistance,
//                maxVelocity,
//                maxAcceleration,
//                maxAcceleration,
//                true
//        );
//
//        boolean reverse = false;
//        double deltaT = reverseMotionProfile.getTime();
//        double velocity = maxVelocity;
//        SimpleMatrix speeds = new SimpleMatrix(
//                new double[][]{
//                        {0},
//                        {0},
//                        {0}
//
//                }
//        );
//        SimpleMatrix accelerations = new SimpleMatrix(
//                new double[][]{
//                        {0},
//                        {0},
//                        {0}
//                }
//        );
//        telemetry.addData("Robot velocity ", 0);
//        telemetry.addData("Target velocity ", 0);
//        telemetry.addLine("State " + 0);
//        telemetry.update();
//
//        waitForStart();
//
//        looptime.reset();
//        lapTime.reset();
//        while (opModeIsActive()) {
//            drivetrain.localize();
//            if (reverse) {
//                velocity = reverseMotionProfile.getVelocity(lapTime.seconds());
//                speeds.set(0, 0, velocity);
//                accelerations.set(0, 0, reverseMotionProfile.getAcceleration(lapTime.seconds()));
//                drivetrain.setWheelSpeedAcceleration(
//                        mecanumKinematicModel.inverseKinematics(speeds),
//                        mecanumKinematicModel.inverseKinematics(accelerations)
//                );
//            } else {
//                velocity = motionProfile.getVelocity(lapTime.seconds());
//                speeds.set(0, 0, velocity);
//                accelerations.set(0, 0, motionProfile.getAcceleration(lapTime.seconds()));
//                drivetrain.setWheelSpeedAcceleration(
//                        mecanumKinematicModel.inverseKinematics(speeds),
//                        mecanumKinematicModel.inverseKinematics(accelerations)
//                );
//            }
//            looptime.reset();
//            telemetry.addData("Robot velocity ", drivetrain.state.get(3, 0));
//            telemetry.addData("Robot x pos ", drivetrain.state.get(0, 0));
//            telemetry.addData("Target velocity ", velocity);
//            telemetry.addData(
//                    "Robot acceleration ",
//                    motionProfile.getAcceleration(lapTime.seconds())
//            );
//            telemetry.addData(
//                    "Robot position ",
//                    motionProfile.getPosition(lapTime.seconds())
//            );
//            telemetry.addData("Distance ", motionProfile.getDistance());
//            telemetry.update();
//            if (lapTime.seconds() > deltaT) {
//                reverse = !reverse;
//                lapTime.reset();
//            }
//        }
//    }
//}
